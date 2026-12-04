#!/usr/bin/env python3
"""Pupper FC drive bridge: laptop UDP velocity packets -> geometry_msgs/Twist.

Wire format (one JSON object per datagram, SPEC.md):
    {"v":2,"robot":id,"sid":hex,"seq":int,"t":float,"vx":m/s,"vy":m/s,"wz":rad/s,"ttl":s,"mac":hex}
    mac = HMAC-SHA256(shared key, canonical JSON of every other field)

Behaviour:
- Admits a packet only if its MAC is valid, `robot` is this bridge's --robot-id, the
  sender address is allowed (--allow-from), and it is not a replay: within a sender
  session (`sid`) seq must increase; `t` (laptop clock) may not fall more than
  REPLAY_WINDOW_S behind the newest accepted `t`; a retired sid is never accepted again.
  A new sid with a valid MAC starts a new session (laptop restart).
- Rejected packets are counted and never acked. Accepted packets get a signed ack
  {"v":2,"robot":..,"sid":..,"ack":seq,"ok":true,"imu":..,"profile":..,"bridge":{stats},"mac":..}.
  Optional "gz": {"wz","yaw","n","ms"} = measured yaw rate for the laptop's heading between tag fixes
  (YawRate below); omitted while the IMU is bad/stalled or before the first sample. Laptops ignore it if old.
- Publishes the latest accepted command at --rate Hz (default 50) while it is
  younger than its ttl (default 0.25 s, measured on the Pi's monotonic clock).
- When the command expires it publishes zero ONCE and goes silent, so the
  cmd_vel_mux timeout and the gamepad keep authority. Clamps to hard ceilings.
- Replay state (newest accepted `t`, current sid + seq, retired sids) is saved to a
  0600 --state-file at most once a second and on exit, and reloaded on start, so a
  bridge restart does not reopen old sessions. Only laptop `t` values are compared.
- Holds (publishes zero instead of the command, ack `hold`) while:
  * --imu-stop (default on): ImuHealth is "bad" with bad_cause stale/frozen/tilt/stall_long, or reports
    a short driver stall (stall_ms, the v3 driver's BNO stall marker, first 1 s, hold "imu_stall"),
    until it has been ok/warn without a stall for IMU_CLEAR_S (ack `imu_hold: true`). A short stall
    only holds: no lie-down, the walker keeps standing and walking resumes by itself;
  * --mux-guard (default on): the graph does not show exactly one /cmd_vel publisher and
    the mux on our topic, or /cmd_vel went quiet while we publish (ack `mux_ok: false`).
    If the mux disappears after it was seen, the bridge also publishes zero straight to
    /cmd_vel for EMERGENCY_S (a dead mux otherwise leaves the walker on its last command).
- E-stop (SPEC v1.1): an admitted packet with "estop": true, or a tilt above --fallen-tilt-deg held
  for --fallen-hold-s (fallen robot), immediately does the stock R3 action locally: publish
  std_msgs/Empty on /emergency_stop (every active neural controller zeroes kp, kd = estop_kd) and
  ask the controller manager to deactivate the active leg controllers (the SwitchController request
  the stock estop_controller sends on R3, BEST_EFFORT, persistent client). The bridge then LATCHES:
  it publishes only zero, acks carry "estopped": true, and the latch file (--latch-file, 0600)
  survives bridge restarts. Only `fcctl.sh ready ... --confirm` removes it (re-arm).
- IMU lie-down (--imu-lie, default on with --imu-stop; RCA fc/notes/rca-20261124-shaking.md): zero speed
  does not stop a walker policy that reacts to a corrupted IMU (it shook the robot). When ImuHealth stays
  bad (tilt at zero command, frozen values, no messages or a driver stall > 1 s) for IMU_LIE_SUSTAIN_S
  while a walker is active,
  the bridge LATCHES like an e-stop (reason imu_<cause>, latch file, re-arm only via ready --confirm) and
  takes the legs off the policy: one STRICT switch walker -> --liedown controller (the switch fcctl down
  uses; its init blend is pure position control and never reads the IMU, and its policy fade-in keeps the
  policy's share < 1e-3 rad), waits --liedown-wait s, then does the R3 deactivation. If no lie-down
  controller is loaded, the switch is refused or unanswered within IMU_LIE_SWITCH_S, it does the R3
  action at once (legs off, damped drop). A link E-STOP or the fallen cutoff during the lowering does R3
  at once. Acks carry `imu_lie` {phase, reason}.
- Park (SIGUSR1, sent by `fcctl.sh down`/`stop` before the gentle lie-down): from then on it publishes only
  zero (ack `hold: "parked"`) but keeps admitting packets, so a link E-STOP and the fallen cutoff still do
  the R3 action while the robot is lowered (`--legs` includes the lie-down controller). One-way: fcctl stops
  the bridge after the lowering. Logged as "[bridge] PARKED pid=<pid>" (fcctl waits for that line).
- SIGUSR2 (`fcctl.sh estop`, the operator E-STOP over ssh): latches (reason operator_ssh) and does the R3 action
  with the bridge's warm clients, like an e-stop packet. Logged "[bridge] SSH E-STOP pid=<pid>", then
  "[bridge] R3 confirmed". fcctl signals only a bridge that logged "signals pid=<pid>: ... USR2 e-stop".
- Leg kick (--kick CTL, off unless fcctl passes it: stack started with --kick on): a signed packet may carry
  "kick": {"id", "side": left|right} (or {"id", "abort": true}) with zero motion. A NEW id starts one kick if
  the preconditions hold (KickPlay below), else that id ends "refused". The bridge then holds zero, does a
  STRICT switch walker -> CTL, waits for the blend and the controller's clip_status, publishes the clip
  kick_<side> once on /CTL/clip, and after the clip does a STRICT switch back to the walker from a fresh
  controller list (refused twice: R3 action + latch, reason kick_return). E-STOP, fallen cutoff, R3, park and the
  IMU lie-down end the kick "aborted" and never switch back to the walker. Packets without "kick" never change a
  running kick. Acks carry "kick": {id, side, phase, ok, why, ms} once an id was seen; bridge stats "kick_ctl".
- The R3 deactivation is sent only once the switch service is discovered (until then /emergency_stop is
  republished every R3_ESTOP_REPUB_S; no try is spent); acks carry "legs_off" while latched: true only once the
  controller manager shows no leg controller active ("estopped" alone says only that the latch is set).

Everything except `main()` is ROS-free so it can be unit tested on the laptop
(tests/test_drive_bridge.py). fc/link.py imports the signing helpers from here.
"""
from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import math
import os
import re
import socket
import stat
import sys
import threading
import time
import traceback
from dataclasses import dataclass

# Orientation for a cold reader (the module docstring above is also the --help text, so it is left as it is).
# Who runs it: `fcctl.sh bridge start` on the Pi (detached, log ~/fc-v1/logs/bridge.log; `ready` calls that as its
#   last step). `fcctl.sh bridge stop` / `stop` / `down` end it with SIGINT (SIGTERM if it has not exited 5 s
#   later). A second bridge on the same port fails to bind and exits.
# What it does to the robot, all through ROS: publishes Twist on --topic (a cmd_vel_mux input, never /cmd_vel,
#   except zeros for EMERGENCY_S when the mux is lost); publishes /emergency_stop and asks the controller manager to
#   switch leg controllers (R3 action = deactivate; IMU lie-down = walker -> lie-down; kick = walker <-> kick). It
#   writes two files: the replay state and the e-stop latch. It sends no joint command itself.
# What it never does: clear the e-stop latch (no code path here does; a restart re-reads the latch file, and only
#   `fcctl.sh ready --confirm` removes that file), answer a packet it did not admit, or publish a non-zero command
#   older than its ttl.
# Layout: pure logic first (BridgeCore, the guards, ImuLie, KickPlay, R3Tracker: no ROS, the caller passes `now` from
#   time.monotonic()), then main() with every ROS call. Threads and loop order: main()'s docstring.
#
# The stops, weakest to strongest, and where each lives:
#   ttl dead-man  BridgeCore.tick: no fresh packet -> one zero, then silence (the mux's own timeout then applies)
#   hold          ImuGuard / MuxGuard / a running kick -> zero instead of the command, released by itself
#   park          SIGUSR1 -> zero only until the process ends (fcctl down/stop owns the legs)
#   e-stop latch  BridgeCore.trip -> zero only until re-arm. A trip while running also starts the R3 action (legs
#                 off; the IMU lie-down lowers the robot first). Paths that set it: next to BridgeCore.estopped.
#
# Hard ceilings (softer caps live in the laptop params). vx follows the stack's walker speed cap
# (fcctl passes --max-vx from the per-start overlay, SPEC v1.1 --speed-cap) but never above MAX_VX_CAP.
MAX_VX = 0.5
MAX_VX_CAP = 1.5                 # = stack_overlay SPEED_CAP_RANGE top (policy trained vx range)
MAX_VY = 0.3
MAX_WZ = 2.0
DEFAULT_TTL = 0.25
MAX_TTL = 0.5          # a packet can never hold motion longer than the mux timeout
MAX_DATAGRAM = 1024
VERSION = 2
REPLAY_WINDOW_S = 2.0  # packet t may trail the newest accepted t by at most this (laptop clock)
MAX_RETIRED_SIDS = 64
STATE_SAVE_PERIOD_S = 1.0
IMU_CLEAR_S = 1.0      # ImuHealth must read ok/warn this long before an IMU hold releases
MUX_STALL_S = 0.5      # publishing this long with no /cmd_vel traffic => mux stalled (it republishes at 20 Hz)
EMERGENCY_S = 2.0      # direct zero on /cmd_vel for this long after the mux is lost
FALLEN_TILT_DEG = 45.0  # SPEC v1.1 fallen_tilt_deg
FALLEN_HOLD_S = 0.5     # tilt must stay above the limit this long (a kick or bump is shorter)
R3_RETRY_S = 1.0        # resend the deactivation if the legs are not confirmed inactive after this
# Sends only once the switch service is discovered (a try sent into the void used to count: a bridge started a
# few s before the stop sent all 3 nowhere, Dec 2 timeout audit risk 1); 30 tries = 30 s of resends after that.
R3_MAX_TRIES = 30
R3_ESTOP_REPUB_S = 1.0  # /emergency_stop again this often while the switch service is not discovered yet
IMU_LIE_CAUSES = ("tilt", "frozen", "stale", "stall_long")
# A SHORT driver-reported BNO stall (ImuHealth stall_ms set, level "warn", <= imu stall_long_ms = 1 s) only
# holds zero (cause "stall"): the walker keeps standing on the held orientation and the hold releases
# IMU_CLEAR_S after valid data returns. Longer ("stall_long"), frozen, stale or tilt => lie down + latch
# (fc/notes/imu-filter.md, v3).
IMU_LIE_SUSTAIN_S = 0.75  # ImuHealth bad this long, walker active => lie down + latch (RCA 2026-11-24)
IMU_LIE_SWITCH_S = 1.0    # STRICT walker -> lie-down switch must be answered ok within this, else R3
IMU_LIE_WAIT_S = 3.5      # lie-down blend (stack.json init_s 2.5) + hold 1.0, then legs off (like fcctl down)
# Leg kick (KickPlay). Phases end in one of KICK_TERMINAL; ok is true only for "done".
KICK_SIDES = ("left", "right")
KICK_TERMINAL = ("done", "aborted", "failed", "refused")
KICK_BLEND_S = 1.5        # default only: fcctl passes --kick-blend-s = the kick slot's init_s + fade_s (stack.json kick)
WALKER_BLEND_S = 4.2      # stock walker init 2 + fade 2, plus margin: zero motion until the walker is back
KICK_STILL_S = 0.3        # commanded zero at least this long before a kick starts
KICK_STATES_AGE_S = 1.0   # the cached controller list must be this fresh for a kick to start
KICK_MAX_WZ = 0.3         # rad/s: the robot must not turn (measured gyro, when known)
KICK_SWITCH_S = 1.0       # a STRICT switch must be answered within this
KICK_LIST_S = 2.0         # a fresh list_controllers must answer within this
KICK_BLEND_CAP_S = 2.0    # blend + this without clip_status / clip subscriber: no kick, switch back
KICK_CLIP_RETRY_S = 1.5   # clip_status not showing the kick this long after the publish: publish once more
KICK_CLIP_CAP_S = 5.0     # from the last publish: the clip must be over by then (stand_idle queue 1 s + clip 3 s)
KICK_CLIP_TAIL_S = 0.3    # after clip_status is back at stand_idle
KICK_RETURN_TRIES = 2     # STRICT switch back tries, then the R3 action
KICK_RECENT_IDS = 32      # ids seen; a seen id never starts a kick again
KICK_ARM_TTL_S = 1.0      # armed (in the kick pose, waiting for fire): no request for the id this long -> walker
DEFAULT_KEY_FILE = "~/fc-v1/robot/link.key"
DEFAULT_STATE_FILE = "~/fc-v1/run/bridge_state.json"
DEFAULT_LATCH_FILE = "~/fc-v1/run/estop.json"
_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,32}$")
_MAC_RE = re.compile(r"^[0-9a-f]{64}$")


# --------------------------------------------------------------------------- auth

class KeyFileError(RuntimeError):
    """The link key file cannot be used (missing, loose mode, not hex, too short). main() refuses to start."""


def load_key(path: str) -> bytes:
    """Read a hex key file. Refuses missing, short, or group/other-accessible files."""
    path = os.path.expanduser(path)
    try:
        st = os.stat(path)
    except OSError:
        raise KeyFileError(f"key file {path} missing (python -m fc.robot.keygen on the laptop, then stage.sh)") from None
    if stat.S_IMODE(st.st_mode) & 0o077:
        raise KeyFileError(f"key file {path} has mode {stat.S_IMODE(st.st_mode):o}; chmod 600 it")
    try:
        key = bytes.fromhex(open(path).read().strip())
    except ValueError:
        raise KeyFileError(f"key file {path} is not hex") from None
    if len(key) < 16:
        raise KeyFileError(f"key file {path} is shorter than 16 bytes")
    return key


def canonical(msg: dict) -> bytes:
    """Bytes that the MAC covers: every field except "mac", sorted keys, compact."""
    body = {k: v for k, v in msg.items() if k != "mac"}
    return json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def mac_of(key: bytes, msg: dict) -> str:
    """Hex HMAC-SHA256 of canonical(msg). Raises ValueError if msg holds NaN/inf."""
    return hmac.new(key, canonical(msg), hashlib.sha256).hexdigest()


def sign(key: bytes, msg: dict) -> bytes:
    """Serialize msg with its "mac" field added."""
    return json.dumps({**msg, "mac": mac_of(key, msg)}, separators=(",", ":"), allow_nan=False).encode()


def verify(key: bytes, msg: dict) -> bool:
    """True if msg["mac"] is 64 lowercase hex digits and equals the MAC of the other fields (constant-time compare)."""
    mac = msg.get("mac")
    if not isinstance(mac, str) or not _MAC_RE.match(mac):
        return False
    try:
        return hmac.compare_digest(mac, mac_of(key, msg))
    except ValueError:  # NaN/inf cannot be canonicalized
        return False


@dataclass(frozen=True)
class Cmd:
    """One authenticated packet after parse_packet. vx, vy (m/s) and wz (rad/s) are already clamped to the ceilings
    (clamped = a value was cut); ttl (s) is already capped at max_ttl; t is the laptop's clock, used only for the
    replay check. estop true = zero motion."""
    robot: str
    sid: str
    seq: int
    vx: float
    vy: float
    wz: float
    ttl: float
    t: float
    clamped: bool
    estop: bool = False
    kick: tuple | None = None   # (id, side, abort, fire): side "left"|"right" for a request, None with abort True


class PacketError(ValueError):
    """A datagram parse_packet refuses. reason is a short code (too_large, not_json, bad_mac, bad_<field>, ...);
    seq is set only when the MAC was valid and seq itself was usable."""

    def __init__(self, reason: str, seq: int | None = None):
        super().__init__(reason)
        self.reason = reason
        self.seq = seq


def _number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, float(value)))


def parse_packet(data: bytes, key: bytes, default_ttl: float = DEFAULT_TTL, max_ttl: float = MAX_TTL,
                 max_vx: float = MAX_VX) -> Cmd:
    """Authenticate and validate one datagram; return a clamped Cmd or raise PacketError.

    The MAC is checked before any field is trusted. Robot id and replay checks are
    BridgeCore's job (they need session state). An e-stop packet ("estop": true) always
    carries zero motion here, whatever its motion fields say."""
    if len(data) > MAX_DATAGRAM:
        raise PacketError("too_large")
    try:
        msg = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        raise PacketError("not_json") from None
    if not isinstance(msg, dict):
        raise PacketError("not_object")
    if not verify(key, msg):
        raise PacketError("bad_mac")
    seq = msg.get("seq")
    seq = seq if isinstance(seq, int) and not isinstance(seq, bool) and seq >= 0 else None
    if msg.get("v") != VERSION:
        raise PacketError("bad_version", seq)
    if seq is None:
        raise PacketError("bad_seq")
    for key_ in ("robot", "sid"):
        if not isinstance(msg.get(key_), str) or not _ID_RE.match(msg[key_]):
            raise PacketError("bad_" + key_, seq)
    for key_ in ("vx", "vy", "wz", "t"):
        if not _number(msg.get(key_)):
            raise PacketError("bad_" + key_, seq)
    ttl = msg.get("ttl", default_ttl)
    if not _number(ttl) or ttl <= 0:
        raise PacketError("bad_ttl", seq)
    estop = msg.get("estop", False)
    if not isinstance(estop, bool):
        raise PacketError("bad_estop", seq)
    if estop:   # an e-stop wins over any kick value, even a malformed one
        return Cmd(msg["robot"], msg["sid"], seq, 0.0, 0.0, 0.0, min(float(ttl), max_ttl), float(msg["t"]), False, True)
    kick = parse_kick(msg["kick"]) if "kick" in msg else None
    if "kick" in msg and kick is None:
        raise PacketError("bad_kick", seq)
    if kick is not None and (msg["vx"], msg["vy"], msg["wz"]) != (0, 0, 0):
        raise PacketError("bad_kick", seq)   # a kick packet carries zero motion (the laptop forces it)
    vx, vy, wz = (_clamp(msg["vx"], max_vx), _clamp(msg["vy"], MAX_VY), _clamp(msg["wz"], MAX_WZ))
    clamped = (vx, vy, wz) != (float(msg["vx"]), float(msg["vy"]), float(msg["wz"]))
    return Cmd(msg["robot"], msg["sid"], seq, vx, vy, wz, min(float(ttl), max_ttl), float(msg["t"]), clamped,
               kick=kick)


def parse_kick(value) -> tuple | None:
    """(id, side, abort, fire) from a packet's "kick" value, or None if malformed.
    {"id", "side": "left"|"right"[, "fire": bool]} = request (fire false: switch in and hold the kick pose, "armed";
    fire true or absent: play the clip as soon as the kick controller is ready); {"id", "abort": true} = abort that id.
    No other keys."""
    if not isinstance(value, dict) or not isinstance(value.get("id"), str) or not _ID_RE.match(value["id"]):
        return None
    if set(value) in ({"id", "side"}, {"id", "side", "fire"}) and value["side"] in KICK_SIDES \
            and isinstance(value.get("fire", True), bool):
        return (value["id"], value["side"], False, value.get("fire", True))
    if set(value) == {"id", "abort"} and value["abort"] is True:
        return (value["id"], None, True, False)
    return None


class BridgeCore:
    """Packet admission (auth, robot id, replay) + ttl dead-man. Pure logic; the caller supplies `now`."""

    def __init__(self, key: bytes, robot_id: str, default_ttl: float = DEFAULT_TTL, max_ttl: float = MAX_TTL,
                 allow_from: frozenset[str] | None = None, replay_window_s: float = REPLAY_WINDOW_S,
                 max_vx: float = MAX_VX):
        self.key, self.robot_id = key, robot_id
        self.default_ttl = default_ttl
        self.max_ttl = max_ttl
        if not 0.0 < max_vx <= MAX_VX_CAP:
            raise ValueError("max_vx must be in (0, %.2f]" % MAX_VX_CAP)
        self.max_vx = max_vx
        # E-STOP latch. Set only by trip(); nothing in this process clears it (re-arm = `fcctl.sh ready --confirm`
        # stops this bridge, removes the latch file and starts a new one). Who calls trip(), with the reason:
        #   on_packet            "link"          an admitted packet with "estop": true
        #   main, at start       latch file's    the latch file exists (unreadable counts): latched, no R3 action sent
        #   main, IMU callback   "fallen"        FallenGuard: tilt above the limit for the hold time
        #   main, SIGUSR2        "operator_ssh"  `fcctl.sh estop`
        #   main, lie_start      "imu_<cause>"   ImuLie fired (lowered first, legs off after)
        #   main, kick_do        "kick_unknown" / "kick_return"   a kick whose controller state cannot be restored
        # While latched tick() returns only zero and make_ack() says "estopped". A second trip is a no-op (the
        # first reason stays); whether the R3 action runs again is main()'s business, see there.
        self.estopped = False                # latched: only zero is published until a re-arm (restart)
        self.estop_reason: str | None = None
        self.parked = False                  # SIGUSR1 (fcctl down/stop): zero only, e-stop still admitted
        self.allow_from = frozenset(allow_from) if allow_from else None
        self.replay_window_s = replay_window_s
        self.cmd: Cmd | None = None
        self.cmd_time = -math.inf
        self.motion_end = -math.inf          # when the newest commanded motion ended (or will end at its ttl)
        self.kick_req: tuple | None = None   # newest admitted kick request (id, side, abort, fire); take_kick() clears
        self.publishing = False
        self.sid: str | None = None          # current sender session
        self.last_seq = -1                   # newest accepted seq in that session
        self.newest_t = -math.inf            # newest accepted packet t (sender clock)
        self.retired: list[str] = []         # earlier sids, never accepted again
        self.stats = {"rx": 0, "ok": 0, "bad": 0, "auth": 0, "robot": 0, "replay": 0, "denied": 0,
                      "sessions": 0, "clamped": 0, "pub": 0, "zero": 0, "held": 0, "estop": 0}
        self.last_error: str | None = None

    def _reject(self, stat_key: str, reason: str, seq: int | None):
        """Count a refused packet and remember why (stats, snapshot "err"). The command in force is not touched."""
        self.stats[stat_key] += 1
        self.last_error = reason
        return False, seq, reason

    def on_packet(self, data: bytes, now: float, src_ip: str | None = None) -> tuple[bool, int | None, str | None]:
        """Admit one datagram. Returns (accepted, seq, error_reason). Ack only when accepted.
        now: the Pi's monotonic clock; it starts the packet's ttl (the dead-man in tick())."""
        self.stats["rx"] += 1
        # Order: source address, MAC and fields (parse_packet), robot id, then replay. Nothing below the MAC check
        # runs for a packet that is not signed with the shared key.
        if self.allow_from is not None and src_ip not in self.allow_from:
            return self._reject("denied", "denied_source", None)
        try:
            cmd = parse_packet(data, self.key, self.default_ttl, self.max_ttl, self.max_vx)
        except PacketError as error:
            return self._reject("auth" if error.reason == "bad_mac" else "bad", error.reason,
                                None if error.reason == "bad_mac" else error.seq)
        if cmd.robot != self.robot_id:
            return self._reject("robot", "wrong_robot", cmd.seq)
        # Replay: an old laptop time, a seq that does not increase within the current session, or a retired
        # session id. A recorded packet (an old E-STOP included) is refused by the same rules.
        if cmd.t < self.newest_t - self.replay_window_s:
            return self._reject("replay", "stale_t", cmd.seq)
        if cmd.sid == self.sid:
            if cmd.seq <= self.last_seq:
                return self._reject("replay", "old_seq", cmd.seq)
        elif cmd.sid in self.retired:
            return self._reject("replay", "old_sid", cmd.seq)
        else:  # authenticated new sender session (laptop restart)
            if self.sid is not None:
                self.retired = (self.retired + [self.sid])[-MAX_RETIRED_SIDS:]
            self.sid = cmd.sid
            self.stats["sessions"] += 1
        # Admitted: this packet replaces the command in force and restarts the ttl dead-man (cmd_time).
        self.cmd, self.cmd_time, self.last_seq = cmd, now, cmd.seq
        if (cmd.vx, cmd.vy, cmd.wz) != (0.0, 0.0, 0.0):
            self.motion_end = now + cmd.ttl
        else:
            self.motion_end = min(self.motion_end, now)
        if cmd.kick is not None and not cmd.estop:
            self.kick_req = cmd.kick
        self.newest_t = max(self.newest_t, cmd.t)
        self.stats["ok"] += 1
        self.stats["clamped"] += int(cmd.clamped)
        if cmd.estop:
            self.stats["estop"] += 1
            self.trip("link")
        return True, cmd.seq, None

    def trip(self, reason: str) -> bool:
        """Latch the e-stop. True only on the first trip (the caller then does the R3 action once)."""
        if self.estopped:
            return False
        self.estopped, self.estop_reason = True, reason
        return True

    def still_for(self, now: float) -> float:
        """Seconds since the bridge was last asked to move (negative while a motion command is still fresh)."""
        return now - self.motion_end

    def take_kick(self) -> tuple | None:
        """The newest admitted kick request since the last call (then forgotten), or None. Only the newest is
        kept: main() polls this at 20 Hz while packets arrive at 30 Hz."""
        req, self.kick_req = self.kick_req, None
        return req

    def park(self) -> bool:
        """Zero-only from now on (still admits packets, so an e-stop still trips). True the first time."""
        if self.parked:
            return False
        self.parked = True
        return True

    # -- replay state persistence (bridge restart must not reopen old sessions)
    def replay_state(self) -> dict:
        """What a restarted bridge needs to refuse old packets (JSON-able; saved by StateSaver / save_replay_state)."""
        return {"newest_t": self.newest_t if math.isfinite(self.newest_t) else None,
                "sid": self.sid, "last_seq": self.last_seq, "retired": list(self.retired)}

    def restore_replay(self, state: dict) -> None:
        """Resume from a saved replay_state(). The saved sid stays current (a laptop that kept
        running continues with higher seqs); its seq <= last_seq and every retired sid stay dead."""
        t = state.get("newest_t")
        if t is not None:
            self.newest_t = float(t)
        self.sid = state.get("sid")
        self.last_seq = int(state.get("last_seq", -1))
        self.retired = list(state.get("retired") or [])[-MAX_RETIRED_SIDS:]

    def make_ack(self, seq: int, profile: str, imu: dict | None, bridge: dict,
                 hold: str | None = None, imu_hold: bool = False, mux_ok: bool | None = None,
                 imu_lie: dict | None = None, gz: dict | None = None, legs_off: bool | None = None,
                 kick: dict | None = None) -> bytes:
        """Signed reply for an accepted packet. hold: why commands are being replaced by zero.
        gz: YawRate.ack() (added only when given, so older laptops and tests see the same ack).
        legs_off (given while latched): the controller manager confirmed no leg controller is active. "estopped"
        only says the latch is set; the app says "legs off" only on legs_off."""
        msg = {"v": VERSION, "robot": self.robot_id, "sid": self.sid, "ack": seq, "ok": True,
               "profile": profile, "imu": imu, "bridge": bridge,
               "hold": "estopped" if self.estopped else "parked" if self.parked else hold,
               "imu_hold": imu_hold, "mux_ok": mux_ok, "imu_lie": imu_lie,
               "estopped": self.estopped}
        if gz is not None:
            msg["gz"] = gz
        if legs_off is not None:
            msg["legs_off"] = bool(legs_off)
        if kick is not None:
            msg["kick"] = kick
        return sign(self.key, msg)

    def tick(self, now: float, hold: bool = False) -> tuple[float, float, float] | None:
        """Called at the publish rate. Returns the Twist to publish, or None for silence.
        hold: publish zero instead of the fresh command (keeps the mux input alive, refuses motion).
        A latched e-stop or a park always holds."""
        hold = hold or self.estopped or self.parked
        # Dead-man: the newest admitted packet counts only while younger than its own ttl (<= max_ttl), measured
        # from its arrival on this clock. After that: one zero, then None until the next admitted packet. A hold
        # follows the same timing (zeros only while packets keep arriving), so it never keeps the mux input alive
        # by itself.
        if self.cmd is not None and now - self.cmd_time < self.cmd.ttl:
            self.publishing = True
            if hold:
                self.stats["held"] += 1
                return (0.0, 0.0, 0.0)
            self.stats["pub"] += 1
            return (self.cmd.vx, self.cmd.vy, self.cmd.wz)
        if self.publishing:
            self.publishing = False
            self.stats["zero"] += 1
            return (0.0, 0.0, 0.0)
        return None

    def shutdown(self) -> tuple[float, float, float] | None:
        """Final output on exit: zero once if we were driving, else nothing."""
        if self.publishing:
            self.publishing = False
            self.cmd = None
            self.stats["zero"] += 1
            return (0.0, 0.0, 0.0)
        return None

    def commanding_zero(self, now: float, hold: bool = False) -> bool:
        """True when the robot is not being asked to move by this bridge (a hold publishes zero)."""
        if hold or self.estopped or self.parked or self.cmd is None or now - self.cmd_time >= self.cmd.ttl:
            return True
        return self.cmd.vx == 0.0 and self.cmd.vy == 0.0 and self.cmd.wz == 0.0

    def snapshot(self, now: float) -> dict:
        """Counters and state for the acks ("bridge") and the log. age_ms: age of the newest admitted packet."""
        age = None if self.cmd is None else round((now - self.cmd_time) * 1000.0, 1)
        return {**self.stats, "active": self.publishing, "last_seq": None if self.cmd is None else self.cmd.seq,
                "age_ms": age, "err": self.last_error, "robot_id": self.robot_id, "max_vx": self.max_vx,
                "estopped": self.estopped, "estop_reason": self.estop_reason, "parked": self.parked}


def load_replay_state(path: str) -> dict | None:
    """Saved BridgeCore.replay_state(), or None if there is no file. Raises ValueError if unusable
    (fail closed: the operator decides with --reset-replay)."""
    path = os.path.expanduser(path)
    try:
        with open(path, "rb") as f:
            raw = f.read()
    except FileNotFoundError:
        return None
    except OSError as error:
        raise ValueError(f"replay state {path} unreadable ({error}); restart with --reset-replay") from None
    if not raw.strip(b"\0 \n"):   # empty or all NUL: a power cut before the data reached the disk, not a tampered file
        print(f"[bridge] replay state {path} empty/zeroed (power cut while saving?): starting fresh", file=sys.stderr, flush=True)
        return None
    try:
        state = json.loads(raw)
    except ValueError as error:
        raise ValueError(f"replay state {path} unreadable ({error}); restart with --reset-replay") from None
    ok = (isinstance(state, dict)
          and (state.get("newest_t") is None or _number(state.get("newest_t")))
          and (state.get("sid") is None or (isinstance(state.get("sid"), str) and _ID_RE.match(state["sid"])))
          and isinstance(state.get("last_seq"), int) and not isinstance(state.get("last_seq"), bool)
          and isinstance(state.get("retired"), list)
          and all(isinstance(x, str) and _ID_RE.match(x) for x in state["retired"]))
    if not ok:
        raise ValueError(f"replay state {path} malformed; restart with --reset-replay")
    return state


def save_replay_state(path: str, state: dict) -> None:
    """Atomic, durable 0600 write: tmp, fsync, rename, fsync the directory. Without the fsyncs a power cut left
    mts with a bridge_state.json of 402 NUL bytes (Nov 30): the rename reached the disk before the data, the
    bridge then refused to start ("unreadable ... --reset-replay") and Ready stood the robot without a link."""
    path = os.path.expanduser(path)
    tmp = f"{path}.tmp{os.getpid()}"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    try:
        os.fchmod(fd, 0o600)
        os.write(fd, json.dumps(state, separators=(",", ":"), allow_nan=False).encode())
        os.fsync(fd)
    finally:
        os.close(fd)
    os.replace(tmp, path)
    try:
        dfd = os.open(os.path.dirname(path) or ".", os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
    except OSError:
        pass


class StateSaver:
    """The periodic replay-state save, off the control thread. save_replay_state() fsyncs the SD card; called from
    the main loop it stalled spin / guards / publish for 0.6-1.9 s (Dec 2 floor: the mux-stall and IMU-stale holds
    then zeroed the robot while the UDP thread kept acking). submit() only leaves the newest state for a daemon
    thread and returns: latest wins, at most one pending, and the lock is never held across a syscall. close()
    stops the thread and waits for a write in progress, so the caller's own final save cannot interleave with it
    (same tmp file); a state still pending is dropped (that final save is newer)."""

    def __init__(self, path: str, write=None):
        self.path, self._write = path, write
        self._cv = threading.Condition()
        self._pending = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="state-saver", daemon=True)
        self._thread.start()

    def submit(self, state: dict) -> None:
        """Leave `state` for the saver thread (replaces one not yet written). Returns at once."""
        with self._cv:
            self._pending = state
            self._cv.notify()

    def close(self) -> None:
        """Stop the saver thread and wait for it (a write in progress finishes; a pending state is dropped)."""
        with self._cv:
            self._closed = True
            self._cv.notify()
        self._thread.join()

    def _run(self) -> None:
        while True:
            with self._cv:
                while self._pending is None and not self._closed:
                    self._cv.wait()
                if self._closed:
                    return
                state, self._pending = self._pending, None
            try:
                (self._write or save_replay_state)(self.path, state)
            except Exception as error:   # reported like a failed save on the main thread; the next state is still saved
                print(f"[bridge] replay state save failed: {error!r}", file=sys.stderr, flush=True)


class ImuGuard:
    """IMU hold: set when ImuHealth is bad (IMU_LIE_CAUSES) or reports a short driver stall (stall_ms,
    cause "stall"); released only after clear_s of continuous ok/warn without a stall. Anything else
    ("unknown", None) keeps the current state."""

    def __init__(self, clear_s: float = IMU_CLEAR_S):
        self.clear_s = clear_s
        self.hold = False
        self.cause: str | None = None
        self._good_since: float | None = None

    def update(self, now: float, summary: dict | None) -> bool:
        """Feed one ImuHealth summary (main() does it at 20 Hz). Returns the hold. A bad or stalled reading sets it
        at once and restarts the clear timer; a level "bad" with any other cause neither sets nor releases it."""
        level = summary.get("level") if isinstance(summary, dict) else None
        if level == "bad" and summary.get("bad_cause") in IMU_LIE_CAUSES:
            self.hold, self.cause, self._good_since = True, summary["bad_cause"], None
        elif level in ("ok", "warn") and summary.get("stall_ms") is not None:
            self.hold, self.cause, self._good_since = True, "stall", None
        elif level in ("ok", "warn"):
            if self._good_since is None:
                self._good_since = now
            if self.hold and now - self._good_since >= self.clear_s:
                self.hold, self.cause = False, None
        else:
            self._good_since = None
        return self.hold


class MuxGuard:
    """Is the one cmd_vel_mux there to forward our topic? Inputs: graph counts (polled), /cmd_vel
    receipts, and how long the bridge has been publishing. Pure; the caller supplies `now`."""

    EMERGENCY = ("no_cmd_vel_publisher", "mux_stalled")   # mux lost: walker would hold its last command

    def __init__(self, stall_s: float = MUX_STALL_S):
        self.stall_s = stall_s
        self.pubs = 0                 # /cmd_vel publishers other than ourselves
        self.subs = 0                 # subscribers on our topic
        self.seen = False             # mux observed at least once
        self.last_cmd_vel = -math.inf
        self.why: str | None = "mux_unseen"
        self._emergency_until = -math.inf

    def on_graph(self, cmd_vel_pubs: int, topic_subs: int) -> None:
        """Graph counts from main() (5 Hz). These are endpoint counts, not node names: exactly one /cmd_vel publisher and
        at least one subscriber on our topic are taken to be the mux (fcctl's rosq probe checks the names at start and in
        `status`). `seen` latches on the first such view; before it the hold is "mux_unseen"."""
        self.pubs, self.subs = cmd_vel_pubs, topic_subs
        if cmd_vel_pubs == 1 and topic_subs >= 1:
            self.seen = True

    def on_cmd_vel(self, now: float) -> None:
        """A message arrived on /cmd_vel (main() leaves out the ones seen while its own emergency publisher exists)."""
        self.last_cmd_vel = now

    def check(self, now: float, publishing_since: float | None) -> str | None:
        """Returns None when ok, else the reason. Starts an emergency window on entering a mux-lost state.
        publishing_since: when the bridge's current run of publishing began (None = silent). The stall test needs
        both that run and the /cmd_vel silence to be at least stall_s long, so a silent bridge never reads stalled.
        The window is started once per loss: it is not renewed while the reason stays in EMERGENCY."""
        if not self.seen:
            why = "mux_unseen"
        elif self.pubs == 0:
            why = "no_cmd_vel_publisher"
        elif self.pubs > 1:
            why = "cmd_vel_publishers=%d" % self.pubs
        elif self.subs == 0:
            why = "mux_not_subscribed"
        elif (publishing_since is not None and now - publishing_since >= self.stall_s
              and now - self.last_cmd_vel >= self.stall_s):
            why = "mux_stalled"
        else:
            why = None
        if why in self.EMERGENCY and self.why not in self.EMERGENCY:
            self._emergency_until = now + EMERGENCY_S
        self.why = why
        return why

    def emergency(self, now: float) -> bool:
        """True while the bridge should publish zero directly on /cmd_vel."""
        return now < self._emergency_until


class ImuLie:
    """Corrupted-IMU response, pure (the caller does the ROS calls). Phases:
      idle -> (bad IMU_LIE_SUSTAIN_S with a walker active) fire() -> the caller latches and either
      begin_switch() [lie-down loaded] or r3() [not loaded];
      switching -> switch_answer(ok) -> lowering, or r3 when refused / unanswered by switch_s;
      lowering -> after wait_s: r3 (legs off, the robot rests on its belly).
    step() returns the action due now: "fire" | "r3" | None. Once r3, it stays r3."""

    def __init__(self, sustain_s: float = IMU_LIE_SUSTAIN_S, switch_s: float = IMU_LIE_SWITCH_S,
                 wait_s: float = IMU_LIE_WAIT_S):
        self.sustain_s, self.switch_s, self.wait_s = sustain_s, switch_s, wait_s
        # idle -> fired -> switching -> lowering -> r3, or fired/switching -> r3 directly. "fired" lasts only until
        # the caller's begin_switch() or r3() in the same pass. No transition leads back to idle.
        self.phase = "idle"
        self.reason: str | None = None
        self.why: str | None = None          # why it went to r3 (or how the lowering ended)
        self._bad_since: float | None = None
        self._t: float | None = None         # start of the current phase

    def _bad(self, summary) -> str | None:
        """The bad_cause if this summary is a lie-down case (level bad, cause in IMU_LIE_CAUSES), else None."""
        if isinstance(summary, dict) and summary.get("level") == "bad" \
                and summary.get("bad_cause") in IMU_LIE_CAUSES:
            return summary["bad_cause"]
        return None

    def step(self, now: float, summary, walker_active: bool, blocked: bool = False) -> str | None:
        """blocked: already latched or parked (fcctl down owns the legs): never fire.
        The bad time is counted from the first bad summary and restarts on any summary that is not bad, whether
        or not a walker is active: with no walker active (or blocked) it keeps counting and fires as soon as one is."""
        if self.phase == "idle":
            cause = self._bad(summary)
            if cause is None:
                self._bad_since = None
                return None
            if self._bad_since is None:
                self._bad_since = now
            if walker_active and not blocked and now - self._bad_since >= self.sustain_s:
                self.phase, self.reason, self._t = "fired", "imu_" + cause, now
                return "fire"
            return None
        if self.phase == "switching" and now - self._t >= self.switch_s:
            return self.r3(now, "lie-down switch unanswered after %.1f s" % self.switch_s)
        if self.phase == "lowering" and now - self._t >= self.wait_s:
            return self.r3(now, "lowered; legs off")
        return None

    def begin_switch(self, now: float) -> None:
        """The caller sent the STRICT walker -> lie-down switch: start the switch_s answer timer."""
        if self.phase == "fired":
            self.phase, self._t = "switching", now

    def switch_answer(self, now: float, ok: bool) -> str | None:
        """The switch was answered. ok: start the wait_s lowering timer. Not ok: "r3". An answer that arrives
        after the phase moved on (timed out to r3 already) changes nothing."""
        if self.phase != "switching":
            return None
        if not ok:
            return self.r3(now, "lie-down switch refused")
        self.phase, self._t = "lowering", now
        return None

    def r3(self, now: float, why: str) -> str | None:
        """End a lie-down in progress with legs off now. Returns "r3" once (the caller then fires the R3 action);
        None when idle or already there."""
        if self.phase in ("idle", "r3"):
            return None
        self.phase, self.why, self._t = "r3", why, now
        return "r3"

    @property
    def active(self) -> bool:
        return self.phase != "idle"

    def status(self) -> dict | None:
        return None if self.phase == "idle" else {"phase": self.phase, "reason": self.reason, "why": self.why}


def walker_active(states: dict | None, legs: list[str], liedown: str | None) -> bool:
    """A policy-driven leg controller is active in the latest list_controllers answer."""
    return any((states or {}).get(c) == "active" for c in legs if c != liedown)


def lie_switch_request(states: dict | None, legs: list[str], liedown: str, walker: str,
                       active: list[str] | None = None) -> tuple[list, list]:
    """(activate, deactivate) for the STRICT walker -> lie-down switch (fcctl fc_gentle_down's).
    active: the leg controllers known to be active (KickPlay.active_legs()), else taken from states."""
    if active:
        return [liedown], [c for c in active if c != liedown]
    off = [c for c in legs if c != liedown and (states or {}).get(c) == "active"]
    if not off and walker in legs and walker != liedown:
        off = [walker]
    return [liedown], off


def kick_refusal(kick_ctl: str | None, walker: str, legs: list[str], states: dict | None, states_age: float | None,
                 estopped: bool, parked: bool, hold: str | None, imu_lie_active: bool, still_s: float,
                 wz: float | None, switch_ready: bool = True) -> str | None:
    """Why a new kick id may not start now (None = it may). Any doubt refuses."""
    if not kick_ctl:
        return "no kick controller (stack started without --kick on)"
    if estopped:
        return "e-stopped"
    if parked:
        return "parked"
    if hold is not None:
        return "hold " + hold
    if imu_lie_active:
        return "IMU lie-down"
    if not switch_ready:
        return "switch_controller service not discovered"
    if states is None or states_age is None or states_age > KICK_STATES_AGE_S:
        return "controller list older than %.1f s" % KICK_STATES_AGE_S
    if states.get(kick_ctl) != "inactive":
        return "%s is %s" % (kick_ctl, states.get(kick_ctl, "not loaded"))
    active = [c for c in legs if states.get(c) == "active"]
    if active != [walker]:
        return "the walker is not the only active leg controller (%s)" % (",".join(active) or "none active")
    if still_s < KICK_STILL_S:
        return "motion commanded in the last %.1f s" % KICK_STILL_S
    if wz is not None and abs(wz) > KICK_MAX_WZ:
        return "turning (gyro wz %.2f rad/s)" % wz
    return None


class KickPlay:
    """One leg kick at a time, pure (the caller does the ROS calls; every method returns the actions due).
    Phases: switching -> blending -> playing -> returning -> done; terminal: done|aborted|failed|refused.
      request(id, side, refusal)  a NEW id: refused at once (refusal given) or ("switch_in", token, on, off)
      switching   STRICT walker -> kick. Answer ok -> blending. Refused -> failed (STRICT changed nothing).
                  No answer in KICK_SWITCH_S -> ("list",) and decide from a fresh list; no list in
                  KICK_LIST_S -> ("r3", why): state unknown, legs off.
      blending    hold zero for kick_blend_s, then wait for the kick controller's clip_status and a subscriber
                  on its clip topic (cap + KICK_BLEND_CAP_S -> returning, ends failed). Then playing, or
      armed       (request fire false) hold the kick pose (stand_idle) until touch(fire true) for the same id ->
                  playing at once; no request for the id in KICK_ARM_TTL_S (laptop lost) -> returning (aborted).
      playing     ("publish", "kick_<side>") once, once more if clip_status does not show it within
                  KICK_CLIP_RETRY_S; over KICK_CLIP_TAIL_S after clip_status is back at stand_idle (ends done);
                  cap KICK_CLIP_CAP_S from the last publish (ends failed).
      returning   ("list",), then ("switch_out", token, [walker], [kick]) STRICT from that fresh list; ok -> hold
                  zero walker_blend_s -> the end phase. Refused/unanswered: one retry, then ("r3", why).
      abort(id)   laptop abort: returning now (ends aborted).
      stop(why)   e-stop, fallen, park, IMU lie-down: ends aborted, never switches back (never re-stands).
    A fresh list (asked after the phase began) that shows the kick controller inactive while it should be
    active ends the kick aborted (R3 or gamepad X took the legs). Times are the caller's monotonic `now`."""

    def __init__(self, ctl: str | None, walker: str, kick_blend_s: float = KICK_BLEND_S,
                 walker_blend_s: float = WALKER_BLEND_S):
        self.ctl, self.walker = ctl, walker
        self.kick_blend_s, self.walker_blend_s = kick_blend_s, walker_blend_s
        self.id: str | None = None
        self.side: str | None = None
        self.phase: str | None = None        # None until the first id
        self.why: str | None = None
        self._seen: list[str] = []
        self._t0 = self._t = self._ts = 0.0  # accepted, phase start, sub-step start
        # Sub-step inside switching / returning: "answer" = a switch request is out, "list" = waiting for a fresh
        # controller list, "hold" (returning only) = the walker is back, waiting out its blend. None elsewhere.
        self._sub: str | None = None         # answer | list | hold
        self._token = 0                      # +1 per switch request; an answer with an older token is ignored
        self._list_after = math.inf          # only lists asked at or after this time decide a "list" sub-step
        self._end: str | None = None         # end phase once returning finishes
        self._tries = 0                      # failed switch-back tries (KICK_RETURN_TRIES, then the R3 action)
        self._clip: tuple[str, float] | None = None   # newest clip_status (clip name, when)
        self._pub_t: float | None = None     # last clip publish
        self._pubs = 0                       # clip publishes for this kick (at most 2)
        self._kick_seen = False              # clip_status showed kick_<side> while playing
        self._over_t: float | None = None    # when clip_status went back to stand_idle after the kick clip
        self.fire = True                     # False: stop in "armed" after the blend until touch(fire=True)
        self._last_req = 0.0                 # last request seen for the running id (armed dead-man)

    @property
    def running(self) -> bool:
        """A kick is between its request and a terminal phase. main() holds zero ("kick") for all of it."""
        return self.phase is not None and self.phase not in KICK_TERMINAL

    @property
    def wants_list(self) -> bool:
        """Waiting for a fresh list_controllers answer (the caller asks again every 0.5 s)."""
        return self.running and self._sub == "list"

    def active_legs(self) -> list[str] | None:
        """The leg controller this kick knows to be active (for the IMU lie-down's STRICT switch), else None."""
        if self.phase in ("blending", "armed", "playing") or (self.phase == "returning" and self._sub in ("list", "answer")):
            return [self.ctl]
        if self.phase == "returning" and self._sub == "hold":
            return [self.walker]
        return None

    def status(self, now: float) -> dict | None:
        """The ack's "kick" field for the newest id (None before the first). ok: None while running, then true only
        for "done". ms: time since the id was accepted (it keeps growing after the kick ended)."""
        if self.phase is None:
            return None
        return {"id": self.id, "side": self.side, "phase": self.phase,
                "ok": None if self.running else self.phase == "done", "why": self.why,
                "ms": int(round(max(0.0, now - self._t0) * 1000))}

    # ---- inputs
    def request(self, now: float, kid: str, side: str, refusal: str | None, fire: bool = True) -> list:
        """A kick request from the laptop. refusal: kick_refusal()'s verdict for this moment. An id seen before, or
        any id while another kick runs, is ignored (and that new id is not remembered, so it can start later)."""
        if kid in self._seen or self.running:   # same id: nothing (see touch); a new id waits until this kick ends
            return []
        self._seen = (self._seen + [kid])[-KICK_RECENT_IDS:]
        self.id, self.side, self.why, self._t0, self._end = kid, side, None, now, None
        self.fire, self._last_req = fire, now
        if refusal or not self.ctl or side not in KICK_SIDES:
            self.phase, self.why = "refused", refusal or "bad request"
            return []
        self._token += 1
        self._enter("switching", now, "answer")
        return [("switch_in", self._token, [self.ctl], [self.walker])]

    def touch(self, now: float, kid: str, fire: bool) -> list:
        """The laptop's request again for the running id: keeps an armed kick alive; fire true plays it now."""
        if kid != self.id or not self.running:
            return []
        self._last_req = now
        if fire and not self.fire:
            self.fire = True
            if self.phase == "armed":
                return self._play(now)
        return []

    def abort(self, now: float, kid: str, why: str = "laptop abort") -> list:
        """The laptop's abort for the running id: switch back to the walker now and end "aborted". During the
        switch in it only marks the kick; the switch outcome then decides (see _switched_in)."""
        if kid != self.id or not self.running:
            return []
        if self.phase == "switching":        # wait for the switch outcome, then return
            self._end, self.why = "aborted", why
            return []
        if self.phase == "returning":
            return []
        return self._return(now, "aborted", why)

    def stop(self, now: float, why: str) -> None:
        """End a running kick "aborted" where it is, with no switch back: something else owns the legs now
        (e-stop, park, IMU lie-down). Returns no action on purpose."""
        if self.running:
            self._final("aborted", why)

    def on_clip(self, now: float, name: str) -> None:
        """A clip_status message from the kick controller (name = the clip it is playing). While playing: seeing
        kick_<side> marks the clip started; stand_idle after that marks it over (step() then waits the tail)."""
        self._clip = (name, now)
        if self.phase == "playing":
            if name == "kick_%s" % self.side:
                self._kick_seen, self._over_t = True, None
            elif name == "stand_idle" and self._kick_seen and self._over_t is None:
                self._over_t = now

    def switch_answer(self, now: float, token: int, ok: bool) -> list:
        """The controller manager answered a kick switch (ok false also covers no result). Ignored unless it is
        the newest request and still awaited."""
        if token != self._token or self._sub != "answer":
            return []
        if self.phase == "switching":
            if not ok:
                self._final(self._end or "failed", self.why or "switch to the kick controller refused (nothing changed)")
                return []
            return self._switched_in(now)
        if self.phase == "returning":
            if ok:
                self._sub, self._ts = "hold", now
                return []
            return self._return_retry(now, "switch back to the walker refused")
        return []

    def on_states(self, now: float, states: dict | None, asked: float) -> list:
        """A list_controllers answer. Only lists asked after the current phase began count."""
        if not self.running or states is None:
            return []
        kick_on, walker_on = states.get(self.ctl) == "active", states.get(self.walker) == "active"
        if self.phase in ("switching", "returning") and self._sub == "list":
            if asked < self._list_after:
                return []
            if self.phase == "switching":
                if kick_on:
                    return self._switched_in(now)
                if walker_on:
                    self._final(self._end or "failed", self.why or "switch to the kick controller unanswered (nothing changed)")
                else:
                    self._final("aborted", "no leg controller active (R3?)")
                return []
            if not kick_on and not walker_on:
                self._final("aborted", "no leg controller active (R3?)")
                return []
            if not kick_on:                   # the walker is back already (a late switch answer): let it blend
                self._sub, self._ts = "hold", now
                return []
            self._token += 1
            self._sub, self._ts = "answer", now
            return [("switch_out", self._token, [] if walker_on else [self.walker], [self.ctl])]
        if self.phase in ("blending", "armed", "playing") and asked >= self._t and not kick_on:
            self._final("aborted", "walker re-activated (gamepad X?)" if walker_on else "no leg controller active (R3?)")
        return []

    def step(self, now: float, clip_subs: int = 0) -> list:
        """The timers of the current phase (main() calls it at 20 Hz). clip_subs: subscribers on the clip topic."""
        if not self.running:
            return []
        if self.phase == "switching":
            if self._sub == "answer" and now - self._ts >= KICK_SWITCH_S:
                return self._ask_list(now)
            if self._sub == "list" and now - self._ts >= KICK_LIST_S:
                self._final("failed", "controller manager silent: kick controller state unknown")
                return [("r3", "kick_unknown")]
            return []
        if self.phase == "blending":
            el = now - self._t
            fresh_clip = self._clip is not None and self._clip[1] >= self._t
            if el >= self.kick_blend_s and fresh_clip and clip_subs > 0:
                if not self.fire:
                    self._enter("armed", now, None)
                    return []
                return self._play(now)
            if el >= self.kick_blend_s + KICK_BLEND_CAP_S:
                return self._return(now, "failed", "kick controller not ready (no clip_status or no clip subscriber)")
            return []
        if self.phase == "armed":
            if now - self._last_req >= KICK_ARM_TTL_S:
                return self._return(now, "aborted", "no kick request for %.1f s while armed (laptop lost?)" % KICK_ARM_TTL_S)
            return []
        if self.phase == "playing":
            if self._over_t is not None and now - self._over_t >= KICK_CLIP_TAIL_S:
                return self._return(now, "done", None)
            if now - self._pub_t >= KICK_CLIP_CAP_S:
                return self._return(now, "failed", "clip %s" % ("did not end" if self._kick_seen else "never started"))
            if not self._kick_seen and self._pubs == 1 and now - self._pub_t >= KICK_CLIP_RETRY_S:
                self._pubs, self._pub_t = 2, now   # the cap counts from this publish (queue <= 1 s + clip 3 s)
                return [("publish", "kick_%s" % self.side)]
            return []
        if self.phase == "returning":
            if self._sub == "list" and now - self._ts >= KICK_LIST_S:
                return self._return_retry(now, "no controller list")
            if self._sub == "answer" and now - self._ts >= KICK_SWITCH_S:
                return self._return_retry(now, "switch back to the walker unanswered")
            if self._sub == "hold" and now - self._ts >= self.walker_blend_s:
                self._final(self._end, self.why)
        return []

    # ---- internals
    def _play(self, now: float) -> list:
        """Enter playing and publish the clip name (first publish)."""
        self._enter("playing", now, None)
        self._pub_t, self._pubs, self._kick_seen, self._over_t = now, 1, False, None
        return [("publish", "kick_%s" % self.side)]

    def _enter(self, phase: str, now: float, sub: str | None) -> None:
        self.phase, self._t, self._ts, self._sub = phase, now, now, sub

    def _final(self, phase: str, why: str | None) -> None:
        """End the kick in a terminal phase. It issues no switch itself; a caller that wants legs off returns "r3"."""
        self.phase, self.why, self._sub = phase, why, None

    def _ask_list(self, now: float) -> list:
        """Wait for a controller list asked from now on (an older answer could predate the switch)."""
        self._sub, self._ts, self._list_after = "list", now, now
        return [("list",)]

    def _switched_in(self, now: float) -> list:
        """The kick controller is active. Normally blend; an abort that came during the switch returns at once."""
        if self._end == "aborted":
            return self._return(now, "aborted", self.why)
        self._enter("blending", now, None)
        return []

    def _return(self, now: float, end: str, why: str | None) -> list:
        """Start the switch back to the walker; `end` is the terminal phase once the walker has blended back in."""
        self._end, self.why, self._tries = end, why, 0
        self._enter("returning", now, None)
        return self._ask_list(now)

    def _return_retry(self, now: float, why: str) -> list:
        """A switch-back try failed (no list, refused, unanswered). Under the limit: again from a fresh list. At the
        limit the leg controller state is not trusted any more: ends "failed" and asks for the R3 action (legs off)."""
        self._tries += 1
        if self._tries >= KICK_RETURN_TRIES:
            self._final("failed", "%s (%d tries): R3" % (why, self._tries))
            return [("r3", "kick_return")]
        return self._ask_list(now)


def quat_tilt_deg(quat_xyzw) -> float:
    """Angle between body z and world z, degrees (same formula as imu_health.tilt_deg)."""
    x, y, z, w = quat_xyzw
    n = x * x + y * y + z * z + w * w
    if not (n > 0.0) or not math.isfinite(n):
        return float("nan")
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y) / n))))


class YawRate:
    """Measured yaw rate for the laptop's heading between overhead tag fixes (fc/eye.py), from the same
    sensor_msgs/Imu the bridge already reads (/imu_sensor_broadcaster/imu). Frame: control_board_hardware_
    interface read() rotates the gyro by the mount offset (offset_rotation_matrix * gyro; the FC IMU filter
    v3 publishes sanitized SENSOR-frame rates before that), so angular_velocity is the BODY rate the walker
    observes (neural_controller obs 0-2: x forward, y left, z up). + z = counter-clockwise seen from above =
    the sign of the commanded wz. orientation is body -> world.
      wz   body z rate of the newest sample (rad/s)
      yaw  integral since the bridge started of the WORLD-vertical rate (up . R(q) w: the gait's roll/pitch
           do not leak in), trapezoid, dt from the header stamps (receive clock if a stamp is unusable),
           capped at MAX_DT. The laptop differences it, so the turn between two acks is exact however
           many acks are lost.
      n    samples integrated (a smaller n = bridge restarted)
      ms   age of the newest sample when the ack is built
    Pure; the caller supplies `now` (monotonic)."""

    MAX_DT = 0.1

    def __init__(self):
        self.yaw = 0.0
        self.n = 0
        self.wz = 0.0
        self._w_up: float | None = None
        self._stamp: float | None = None
        self._t: float | None = None

    @staticmethod
    def world_rate(quat_xyzw, w) -> float:
        """World-vertical component of the body rate w: third row of R(q) . w (body z if q is unusable)."""
        x, y, z, qw = quat_xyzw
        n = x * x + y * y + z * z + qw * qw
        if not (0.5 < n < 1.5):
            return float(w[2])
        x, y, z, qw = (v / math.sqrt(n) for v in (x, y, z, qw))
        return 2 * (x * z - qw * y) * w[0] + 2 * (y * z + qw * x) * w[1] + (1 - 2 * (x * x + y * y)) * w[2]

    def update(self, now: float, stamp: float | None, quat_xyzw, w) -> None:
        """One IMU sample. stamp: the message's header time in s (None if unset); w: body rates, rad/s.
        A sample with a non-finite value is dropped whole."""
        if not all(math.isfinite(v) for v in (*quat_xyzw, *w)):
            return
        w_up = self.world_rate(quat_xyzw, w)
        if not math.isfinite(w_up):
            return
        dt = None
        if stamp is not None and self._stamp is not None and 0.0 < stamp - self._stamp <= 1.0:
            dt = stamp - self._stamp
        elif self._t is not None:
            dt = now - self._t
        if dt is not None and self._w_up is not None:
            self.yaw += 0.5 * (w_up + self._w_up) * min(max(dt, 0.0), self.MAX_DT)
        self._w_up, self._stamp, self._t = w_up, stamp, now
        self.wz = float(w[2])
        self.n += 1

    def ack(self, now: float, imu: dict | None = None) -> dict | None:
        """Ack field, or None before the first sample / while ImuHealth says bad or a driver stall."""
        if self._t is None or (isinstance(imu, dict) and (imu.get("level") == "bad" or imu.get("stall_ms") is not None)):
            return None
        return {"wz": round(self.wz, 4), "yaw": round(self.yaw, 5), "n": self.n,
                "ms": int(round(max(0.0, now - self._t) * 1000))}


class FallenGuard:
    """Fallen robot: tilt above limit_deg continuously for hold_s. Non-finite tilt or a sample at or
    below the limit restarts the run. Pure; the caller supplies `now`. limit_deg <= 0 disables it."""

    def __init__(self, limit_deg: float = FALLEN_TILT_DEG, hold_s: float = FALLEN_HOLD_S):
        self.limit_deg, self.hold_s = limit_deg, hold_s
        self._since: float | None = None
        self.tilt: float | None = None

    def update(self, now: float, tilt_deg) -> bool:
        """One tilt sample per IMU message. True while the run above the limit is at least hold_s old (the caller
        trips the latch on the first True). It is fed only by arriving messages: a silent IMU never reads fallen
        (that case is ImuHealth "stale", handled by ImuGuard / ImuLie)."""
        self.tilt = tilt_deg if _number(tilt_deg) else None
        if self.limit_deg <= 0 or self.tilt is None or self.tilt <= self.limit_deg:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.hold_s


def r3_deactivate_list(states: dict | None, walker: str, legs: list[str], kick: str | None = None) -> list[str]:
    """Controllers the R3 action asks to deactivate: the leg controllers active in the latest
    list_controllers answer, plus the walker and the kick controller (either may have been activated since;
    the stock manager's BEST_EFFORT skips inactive names). Only names from `legs`."""
    active = [c for c in legs if (states or {}).get(c) == "active"]
    for c in (walker, kick):
        if c and c in legs and c not in active:
            active.append(c)
    return active


class R3Tracker:
    """When to (re)send the deactivation and when the legs are confirmed inactive. Pure.
    fire() -> send now; each list_controllers answer goes to on_states(); due() says resend
    (no confirmation R3_RETRY_S after the last send, at most R3_MAX_TRIES sends)."""

    def __init__(self, legs: list[str], retry_s: float = R3_RETRY_S, max_tries: int = R3_MAX_TRIES):
        self.legs, self.retry_s, self.max_tries = list(legs), retry_s, max_tries
        # not active -> active (fire) -> confirmed (a controller list with no leg active, after at least one send).
        # One-way: once active it never resets, so one bridge process runs the R3 action at most once. After
        # max_tries unconfirmed sends it stops sending; a later list with no leg active still confirms it.
        self.active = False          # an R3 action is in progress or done
        self.confirmed = False       # sticky: set once, not re-checked (a controller activated later does not clear it)
        self.tries = 0
        self.last_send = -math.inf
        self.times: dict[str, float] = {}   # when each step happened (monotonic), for the latch file's latency_ms

    def fire(self, now: float) -> bool:
        """Start the R3 action. True only the first time."""
        if self.active:
            return False
        self.active, self.times["trip"] = True, now
        return True

    def sent(self, now: float) -> None:
        """The caller sent one deactivation request (it does so only with the switch service discovered)."""
        self.tries += 1
        self.last_send = now
        self.times.setdefault("switch_sent", now)

    def on_response(self, now: float, ok: bool) -> None:
        """The switch service answered. Recorded for the latch file only: confirmation comes from on_states()."""
        self.times.setdefault("switch_answered", now)
        self.times["switch_ok"] = bool(ok)

    def on_states(self, now: float, states: dict | None) -> bool:
        """True when this answer confirms no leg controller is active (first time only)."""
        if not self.active or self.confirmed or states is None or self.tries == 0:
            return False
        if any(states.get(c) == "active" for c in self.legs):
            return False
        self.confirmed = True
        self.times["confirmed"] = now
        return True

    def due(self, now: float) -> bool:
        """A (re)send is due: at once after fire(), then retry_s after each unconfirmed send, up to max_tries."""
        if not self.active or self.confirmed or self.tries >= self.max_tries:
            return False
        return self.tries == 0 or now - self.last_send >= self.retry_s

    def latency_ms(self) -> dict:
        """Milliseconds from the trip to each recorded step (emergency_stop, switch_sent, switch_answered, confirmed)."""
        t0 = self.times.get("trip")
        # a copy: r3_fire adds keys from the UDP thread while the main loop reads this for the latch file
        return {k: round((v - t0) * 1000.0, 1) for k, v in list(self.times.items())
                if t0 is not None and isinstance(v, float) and k != "trip"}


def read_latch(path: str) -> dict | None:
    """The e-stop latch file, or None if there is none. Unreadable or malformed = still latched
    (fail closed): only `fcctl.sh ready ... --confirm` removes it."""
    path = os.path.expanduser(path)
    try:
        with open(path) as f:
            latch = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, ValueError):
        return {"reason": "unreadable_latch_file"}
    return latch if isinstance(latch, dict) else {"reason": "malformed_latch_file"}


def write_latch(path: str, latch: dict) -> None:
    """Atomic 0600 write (tmp + rename), like the replay state."""
    save_replay_state(path, latch)


class RateLoop:
    """Fixed-rate scheduler without drift: next deadline = previous + period."""

    def __init__(self, hz: float, start: float):
        self.period = 1.0 / hz
        self.next = start

    def due(self, now: float) -> bool:
        if now < self.next:
            return False
        # Skip missed periods instead of bursting to catch up.
        self.next += self.period * max(1, math.floor((now - self.next) / self.period) + 1)
        return True


def load_imu_health():
    """Import the IMU lane's ImuHealth if it exists next to this file or as fc.robot."""
    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)
    for name in ("imu_health", "fc.robot.imu_health"):
        try:
            module = __import__(name, fromlist=["ImuHealth"])
            return module.ImuHealth
        except Exception:  # missing or broken module: run without health
            continue
    return None


def safe_summary(health) -> dict | None:
    """ImuHealth.summary() made safe for an ack: None without ImuHealth; level "unknown" if it raises or holds a
    value JSON cannot carry (NaN). "unknown" neither sets nor releases an IMU hold (ImuGuard)."""
    if health is None:
        return None
    try:
        summary = health.summary()
        json.dumps(summary, allow_nan=False)
        return summary
    except Exception as error:
        return {"level": "unknown", "error": type(error).__name__}


# --------------------------------------------------------------------------- ROS


def main(argv=None) -> int:
    """The bridge process. Checks the arguments, the key and the saved replay state first (an error exits before a
    socket or ROS node exists), then runs until SIGINT / SIGTERM (exit 0), a dead UDP thread or an exception in the
    loop (exit 1).

    Threads:
      main         rclpy.spin_once (the IMU, /cmd_vel, clip_status and service-answer callbacks run inside it), then
                   the timed work below. The only thread that sends service requests or publishes Twist.
      udp          daemon: recvfrom -> BridgeCore.on_packet -> signed ack. On a link E-STOP it publishes
                   /emergency_stop itself (r3_fire) before the ack; the deactivation request follows from main.
      state-saver  daemon (StateSaver): writes the replay state file.
    `lock` serialises changes to core, state, the guards, kick, imu_lie and yaw_rate; `r3_lock` those to the
    R3Tracker. The SIGUSR1 / SIGUSR2 handlers only set an Event that the loop reads.

    One pass of the loop, in order:
      1. UDP thread gone -> exit 1 (a deaf bridge must not look alive).
      2. spin_once, at most 5 ms.
      3. SIGUSR1 -> park; SIGUSR2 -> e-stop latch + R3 action.
      4. R3 action in progress: send or resend the deactivation, write the latch file once.
      5. controller list: 2 Hz, 20 Hz while an R3 action is unconfirmed.
      6. mux graph counts, 5 Hz.
      7. guards, 20 Hz: kick request and timers, IMU hold, mux check, the hold reason, IMU lie-down, zero on
         /cmd_vel while the mux is lost.
      8. publish at --rate: BridgeCore.tick() (command, zero, or nothing).
      9. replay state to the saver, at most once per STATE_SAVE_PERIOD_S, when it changed.
    On the way out: one zero Twist if it was publishing, then the final replay-state save. The latch file is
    left as it is."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9870)
    parser.add_argument("--topic", default="/llm_cmd_vel", help="Twist output (a cmd_vel_mux input)")
    parser.add_argument("--imu-topic", default="/imu_sensor_broadcaster/imu", help="'' disables IMU health")
    parser.add_argument("--profile", default=os.environ.get("FC_PROFILE", "unknown"))
    parser.add_argument("--rate", type=float, default=50.0)
    parser.add_argument("--default-ttl", type=float, default=DEFAULT_TTL)
    parser.add_argument("--robot-id", required=True, help="only packets addressed to this id are accepted")
    parser.add_argument("--key-file", default=DEFAULT_KEY_FILE, help="hex HMAC key, mode 0600")
    parser.add_argument("--allow-from", default="", help="comma-separated sender IPs (default: any)")
    parser.add_argument("--state-file", default=DEFAULT_STATE_FILE, help="replay state (0600); '' disables")
    parser.add_argument("--reset-replay", action="store_true", help="ignore (and overwrite) the saved replay state")
    parser.add_argument("--imu-stop", action=argparse.BooleanOptionalAction, default=True,
                        help="hold zero while ImuHealth is bad (stale/frozen/tilt/stall) (default on)")
    parser.add_argument("--mux-guard", action=argparse.BooleanOptionalAction, default=True,
                        help="hold zero unless exactly one mux forwards our topic to /cmd_vel (default on)")
    parser.add_argument("--max-vx", type=float, default=MAX_VX,
                        help="|vx| ceiling, m/s (fcctl: the stack's --speed-cap; at most %.2f)" % MAX_VX_CAP)
    parser.add_argument("--walker", default="neural_controller_default", help="the profile's walker controller")
    parser.add_argument("--legs", default="neural_controller_default",
                        help="space-separated leg controllers the R3 action may deactivate")
    parser.add_argument("--latch-file", default=DEFAULT_LATCH_FILE, help="e-stop latch (0600); '' disables")
    parser.add_argument("--fallen-tilt-deg", type=float, default=FALLEN_TILT_DEG,
                        help="R3 action + latch when the tilt stays above this (0 disables)")
    parser.add_argument("--fallen-hold-s", type=float, default=FALLEN_HOLD_S)
    parser.add_argument("--imu-lie", action=argparse.BooleanOptionalAction, default=True,
                        help="sustained bad IMU with a walker active: latch + lie down + legs off (default on; "
                             "needs --imu-stop)")
    parser.add_argument("--liedown", default="", help="the run's lie-down controller ('' = none: R3 at once)")
    parser.add_argument("--liedown-wait", type=float, default=IMU_LIE_WAIT_S,
                        help="seconds from the lie-down switch to legs off (blend + hold)")
    parser.add_argument("--kick", default="", help="the run's leg-kick controller ('' = none: kick requests refused)")
    parser.add_argument("--kick-blend-s", type=float, default=KICK_BLEND_S,
                        help="kick controller init + fade-in, s (the clip is requested after it)")
    parser.add_argument("--walker-blend-s", type=float, default=WALKER_BLEND_S,
                        help="walker init + fade-in after the switch back, s (zero motion until then)")
    args = parser.parse_args(argv)
    if not (0.0 < args.max_vx <= MAX_VX_CAP):
        parser.error("--max-vx must be in (0, %.2f]" % MAX_VX_CAP)
    legs = args.legs.split()
    if not legs or not all(_ID_RE.match(c) for c in legs + [args.walker]):
        parser.error("bad --legs/--walker")
    if args.liedown and (not _ID_RE.match(args.liedown) or args.liedown not in legs):
        parser.error("--liedown must be one of --legs (the R3 action must be able to switch it off)")
    if not 0.5 <= args.liedown_wait <= 10.0:
        parser.error("--liedown-wait must be 0.5..10 s")
    if args.kick and (not _ID_RE.match(args.kick) or args.kick not in legs or args.kick in (args.walker, args.liedown)):
        parser.error("--kick must be one of --legs, not the walker or the lie-down (the R3 action must switch it off)")
    if not (0.2 <= args.kick_blend_s <= 5.0 and 0.5 <= args.walker_blend_s <= 10.0):
        parser.error("--kick-blend-s must be 0.2..5 s and --walker-blend-s 0.5..10 s")
    if not (1.0 <= args.rate <= 200.0) or not (0.0 < args.default_ttl <= MAX_TTL):
        parser.error("rate must be 1..200 Hz and default ttl in (0, %.2f] s" % MAX_TTL)
    if not _ID_RE.match(args.robot_id):
        parser.error("bad --robot-id")
    try:
        key = load_key(args.key_file)
    except KeyFileError as error:
        parser.error(str(error))
    allow = frozenset(ip.strip() for ip in args.allow_from.split(",") if ip.strip()) or None
    core = BridgeCore(key, args.robot_id, default_ttl=args.default_ttl, allow_from=allow, max_vx=args.max_vx)
    latch0 = read_latch(args.latch_file) if args.latch_file else None
    if latch0 is not None:   # an e-stop from before this bridge started stays latched
        core.trip(str(latch0.get("reason", "latched")))
    if args.state_file and not args.reset_replay:
        try:
            saved = load_replay_state(args.state_file)
        except ValueError as error:
            parser.error(str(error))
        if saved:
            core.restore_replay(saved)
    if args.state_file:
        try:
            save_replay_state(args.state_file, core.replay_state())   # fail now if the path is unwritable
        except OSError as error:
            parser.error(f"cannot write replay state {args.state_file}: {error}")

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Empty
    from controller_manager_msgs.srv import ListControllers, SwitchController

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.bind, args.port))  # EADDRINUSE => another bridge owns the port
    sock.settimeout(0.2)

    # Own SIGINT/SIGTERM ourselves so the context is still alive for the final zero Twist.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("fc_drive_bridge")
    pub = node.create_publisher(Twist, args.topic, 10)
    # R3 action, kept ready so an e-stop costs no discovery time: the stock estop_controller publishes
    # /emergency_stop (active neural controllers zero kp, kd = estop_kd at their next update) and sends
    # SwitchController(deactivate, BEST_EFFORT) to the manager.
    estop_pub = node.create_publisher(Empty, "/emergency_stop", 10)
    switch_cli = node.create_client(SwitchController, "/controller_manager/switch_controller")
    list_cli = node.create_client(ListControllers, "/controller_manager/list_controllers")
    r3 = R3Tracker(legs)
    r3_lock = threading.Lock()      # estop_pub from the UDP thread and the main loop
    ctl = {"states": None, "t": None, "pending": None, "sent": -math.inf}   # latest list_controllers answer (main thread only)
    fallen = FallenGuard(args.fallen_tilt_deg, args.fallen_hold_s)
    lock = threading.Lock()
    started = time.monotonic()
    running = threading.Event()
    running.set()
    park_req = threading.Event()    # set by SIGUSR1 (fcctl down/stop); applied by the main loop
    estop_req = threading.Event()   # set by SIGUSR2 (fcctl estop: the operator E-STOP over ssh); main loop
    import signal
    # Both handlers only set a flag: the main loop does the work on its next pass. park_req is never cleared
    # (park is one-way); estop_req is cleared when handled, so a later SIGUSR2 is handled again.
    signal.signal(signal.SIGUSR1, lambda *_: park_req.set())
    signal.signal(signal.SIGUSR2, lambda *_: estop_req.set())

    health = None
    health_cls = load_imu_health() if args.imu_topic else None
    if health_cls is not None:
        try:
            health = health_cls({})
        except Exception as error:
            node.get_logger().warning(f"ImuHealth init failed: {error!r}; running without IMU health")
    # What is armed. No ImuHealth (module missing, init failed, --imu-topic '') or --no-imu-stop: no IMU hold and
    # no IMU lie-down. --no-imu-lie: hold only. --no-mux-guard: no mux hold and no emergency zero. The fallen cutoff
    # (FallenGuard) is separate: it needs only the IMU topic and a limit above 0, not ImuHealth.
    imu_guard =ImuGuard() if (health is not None and args.imu_stop) else None
    imu_lie = ImuLie(wait_s=args.liedown_wait) if (imu_guard is not None and args.imu_lie) else None
    mux = MuxGuard() if args.mux_guard else None
    emergency_pub = None            # /cmd_vel publisher, exists only while the mux is lost
    state = {"imu": safe_summary(health), "hold": None, "since": None}   # guarded by lock
    yaw_rate = YawRate()            # measured yaw rate into the acks (guarded by lock)
    kick = KickPlay(args.kick or None, args.walker, args.kick_blend_s, args.walker_blend_s)   # guarded by lock
    clip_pub = None
    if args.kick:
        from std_msgs.msg import String   # only with --kick: a bridge without it imports what it did before
        clip_pub = node.create_publisher(String, "/%s/clip" % args.kick, 10)

        def on_clip_status(msg):
            name = (msg.data or "").split(" ")[0]
            with lock:
                kick.on_clip(time.monotonic(), name)

        node.create_subscription(String, "/%s/clip_status" % args.kick, on_clip_status, 10)

    def latch_record(extra=None):
        """The latch file's content: why, when, and how far the R3 action got. fcctl acts on "reason" only (and on
        the file existing); `status` passes the whole record on."""
        rec = {"reason": core.estop_reason, "t_wall": round(time.time(), 3), "pid": os.getpid(),
               "profile": args.profile, "tilt_deg": fallen.tilt, "r3": {"confirmed": r3.confirmed, "tries": r3.tries,
                                                                       "latency_ms": r3.latency_ms()},
               "imu_lie": imu_lie.status() if imu_lie is not None else None, "imu": state.get("imu")}
        rec.update(extra or {})
        return rec

    def save_latch(extra=None):
        """Write the latch file (it is what makes the e-stop survive a bridge restart). A failed write is only
        logged: this process stays latched, a restarted one would not be."""
        if args.latch_file:
            try:
                write_latch(args.latch_file, latch_record(extra))
            except OSError as error:
                print(f"[bridge] latch file write failed: {error!r}", file=sys.stderr, flush=True)

    def r3_fire(now):
        """Called right after core.trip() returned True (UDP thread or IMU callback). Publishes
        /emergency_stop at once; the main loop sends the deactivation within one spin (<= 5 ms).
        Also called from the main loop (SIGUSR2, the end of an IMU lie-down, a kick's "r3"). One-shot per process
        (R3Tracker.fire): once an R3 action has started, a later call publishes and sends nothing more, also when a
        leg controller was activated again in between (gamepad X)."""
        with r3_lock:
            if not r3.fire(now):
                return
            estop_pub.publish(Empty())
            r3.times["emergency_stop"] = time.monotonic()
        print(f"[bridge] E-STOP ({core.estop_reason}): /emergency_stop published, deactivating legs; latched",
              flush=True)

    def lie_r3(now, why):
        """A lie-down in progress must end in the R3 action now (link E-STOP, fallen, refused switch)."""
        if imu_lie is None:
            return
        with lock:
            act = imu_lie.r3(now, why)
        if act == "r3":
            print(f"[bridge] IMU lie-down -> R3: {why}", flush=True)
            r3_fire(now)

    def hold_reason():
        """Why commands are replaced by zero right now, or None. Priority: IMU, mux, a running kick. The latch and
        park are not listed here: BridgeCore.tick() and make_ack() apply them on top."""
        if imu_guard is not None and imu_guard.hold:
            return "imu_" + (imu_guard.cause or "bad")
        if mux is not None and mux.why is not None:
            return mux.why
        if kick.running:
            return "kick"
        return None

    if args.imu_topic and (health is not None or fallen.limit_deg > 0):
        from sensor_msgs.msg import Imu

        def on_imu(msg):
            # Per IMU message: yaw integration for the acks, ImuHealth (told whether we command zero: its tilt
            # test counts only then), and the fallen cutoff. The cutoff trips here, without waiting for the
            # 20 Hz guard pass. Already latched: no second R3 action, except to end a lie-down that is still
            # lowering. An exception from ImuHealth.update() is swallowed here.
            q, w = msg.orientation, msg.angular_velocity
            now = time.monotonic()
            a = msg.linear_acceleration
            st = msg.header.stamp
            stamp = st.sec + st.nanosec * 1e-9 if (st.sec or st.nanosec) else None
            with lock:
                yaw_rate.update(now, stamp, (q.x, q.y, q.z, q.w), (w.x, w.y, w.z))
                zero = core.commanding_zero(now, hold=state["hold"] is not None)
                if health is not None:
                    try:
                        health.update(now, (q.x, q.y, q.z, q.w), (w.x, w.y, w.z), zero, (a.x, a.y, a.z))
                    except Exception:
                        pass
                fell = fallen.update(now, quat_tilt_deg((q.x, q.y, q.z, q.w)))
                tripped = fell and core.trip("fallen")
            if tripped:
                r3_fire(now)
            elif fell:
                lie_r3(now, "fallen during the lie-down")

        node.create_subscription(Imu, args.imu_topic, on_imu, qos_profile_sensor_data)

    if mux is not None:
        def on_cmd_vel(_msg):
            if emergency_pub is None:          # ignore our own emergency zeros
                with lock:
                    mux.on_cmd_vel(time.monotonic())

        node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)

    def twist(values):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = values
        return msg

    def bridge_stats(now):
        """The ack's "bridge" field and the 5 s log line: BridgeCore counters plus the guards' state."""
        snap = core.snapshot(now)
        snap.update(topic=args.topic, up_s=round(now - started, 1), pid=os.getpid(), hold=state["hold"],
                    kick_ctl=args.kick or None,
                    imu_hold=bool(imu_guard and imu_guard.hold),
                    imu_lie=None if imu_lie is None else imu_lie.status(),
                    mux=None if mux is None else {"ok": mux.why is None, "why": mux.why,
                                                  "cmd_vel_pubs": mux.pubs, "topic_subs": mux.subs})
        return snap

    def udp_loop():
        """The receiver thread's body. Per datagram: admit under the lock; on a new link E-STOP publish
        /emergency_stop before anything else; then ack (admitted packets only). The 0.2 s socket timeout is only
        there so the thread notices `running` cleared at exit. A failed ack send is ignored; any other exception
        ends the thread (see udp_thread)."""
        last_log = 0.0
        while running.is_set():
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                if not running.is_set():
                    break               # the socket was closed at exit
                raise
            now = time.monotonic()
            with lock:
                was, sid, stopped = core.publishing, core.sid, core.estopped
                ok, seq, error = core.on_packet(data, now, addr[0])
                tripped = ok and core.estopped and not stopped
            # tripped = this packet set the latch. An E-STOP packet that finds the latch already set starts no new
            # R3 action; it only cuts a lie-down that is still lowering (lie_r3 is a no-op otherwise).
            if tripped:
                r3_fire(now)            # before the ack: the stop goes out first
            elif ok and core.cmd is not None and core.cmd.estop:
                lie_r3(now, "link E-STOP during the lie-down")
            with lock:
                reply = core.make_ack(seq, args.profile, state["imu"], bridge_stats(now), hold=state["hold"],
                                      imu_hold=bool(imu_guard and imu_guard.hold),
                                      mux_ok=None if mux is None else mux.why is None,
                                      imu_lie=None if imu_lie is None else imu_lie.status(),
                                      gz=yaw_rate.ack(now, state["imu"]), legs_off=legs_off_now(),
                                      kick=kick.status(now)) if ok else None
            if reply is not None:  # never answer unauthenticated or replayed packets
                try:
                    sock.sendto(reply, addr)
                except OSError:
                    pass
            if ok and (not was or core.sid != sid):
                print(f"[bridge] commands from {addr[0]}:{addr[1]} sid={core.sid} seq={seq}", flush=True)
            if now - last_log > 5.0:
                last_log = now
                print("[bridge] " + json.dumps(bridge_stats(now)), flush=True)

    def save_state():
        """The final, blocking replay-state save at exit (the periodic ones go through StateSaver)."""
        if args.state_file:
            with lock:
                snapshot = core.replay_state()
            try:
                save_replay_state(args.state_file, snapshot)
            except OSError as error:
                print(f"[bridge] replay state save failed: {error!r}", file=sys.stderr, flush=True)

    # Defined before the UDP thread starts: udp_loop calls it in every ack, and packets already wait on the socket.
    def legs_off_now():
        """For the acks while latched: the R3 action was confirmed, or the latest controller list shows no leg
        controller active (a bridge started latched never fires R3). None while not latched."""
        if not core.estopped:
            return None
        states = ctl["states"]
        return bool(r3.confirmed or (states is not None and not any(states.get(c) == "active" for c in legs)))

    def udp_thread():
        # A dead receiver must not leave a live-looking deaf bridge (Dec 2: a NameError in the first ack killed this
        # thread silently, "READY RAN, NO LINK"). Say why here; the main loop sees the thread gone and exits nonzero.
        try:
            udp_loop()
        except BaseException as error:
            print(f"[bridge] FATAL udp thread died: {error!r}\n{traceback.format_exc()}", file=sys.stderr, flush=True)

    thread = threading.Thread(target=udp_thread, daemon=True)
    thread.start()
    print(f"[bridge] udp {args.bind}:{args.port} -> {args.topic} @ {args.rate:g} Hz, ttl {args.default_ttl}s, "
          f"robot {args.robot_id}, allow {','.join(sorted(allow)) if allow else 'any'}, profile {args.profile}, "
          f"imu {'on ' + args.imu_topic if health else 'off'}, imu-stop {'on' if imu_guard else 'off'}, "
          f"mux-guard {'on' if mux else 'off'}, replay state {args.state_file or 'off'}, max vx {core.max_vx}, "
          f"fallen cutoff {'off' if fallen.limit_deg <= 0 else '%g deg/%g s' % (fallen.limit_deg, fallen.hold_s)}, "
          f"latch {args.latch_file or 'off'}{' LATCHED (' + str(core.estop_reason) + ')' if core.estopped else ''}"
          f"{' (reset)' if args.reset_replay else ''} newest_t {core.replay_state()['newest_t']}, "
          f"domain {os.environ.get('ROS_DOMAIN_ID', '0')}", flush=True)
    # fcctl estop sends SIGUSR2 only to a bridge that printed this line (an older bridge would die of it)
    print(f"[bridge] signals pid={os.getpid()}: USR1 park, USR2 e-stop", flush=True)
    def on_switch_done(fut):
        """Answer to an R3 deactivation request. Logged and timed only; the legs count as off when a controller
        list says so (on_list_done), never on this reply."""
        res = fut.result() if fut.done() and not fut.cancelled() and fut.exception() is None else None
        with r3_lock:
            r3.on_response(time.monotonic(), bool(res is not None and res.ok))
        print(f"[bridge] R3 deactivation answered ok={None if res is None else res.ok}", flush=True)

    def on_list_done(fut):
        """A list_controllers answer: refresh the cached states (ctl), let a running kick decide on it, and
        confirm an R3 action once no leg controller is active (the latch file is rewritten with the timings)."""
        asked = ctl["sent"] if ctl["pending"] is fut else -math.inf   # a dropped request counts as old
        if ctl["pending"] is fut:
            ctl["pending"] = None
        res = fut.result() if fut.done() and not fut.cancelled() and fut.exception() is None else None
        if res is None:
            return
        now = time.monotonic()
        ctl["states"], ctl["t"] = {c.name: c.state for c in res.controller}, now
        with lock:
            acts = kick.on_states(now, ctl["states"], asked)
        kick_do(now, acts)
        with r3_lock:
            confirmed = r3.on_states(now, ctl["states"])
        if confirmed:
            print("[bridge] R3 confirmed: no leg controller active; latency " + json.dumps(r3.latency_ms()), flush=True)
            save_latch()

    def on_lie_switch_done(fut):
        """Answer to the IMU lie-down's STRICT switch. ok: the lowering timer starts. Refused or no result: the R3
        action now (a refused STRICT switch changed nothing: the walker would still be acting on the bad IMU)."""
        res = fut.result() if fut.done() and not fut.cancelled() and fut.exception() is None else None
        ok = bool(res is not None and res.ok)
        print(f"[bridge] IMU lie-down switch answered ok={ok}", flush=True)
        if ok:
            with lock:
                imu_lie.switch_answer(time.monotonic(), True)
        else:
            lie_r3(time.monotonic(), "lie-down switch refused")

    def lie_start(now):
        """ImuLie fired: latch like an e-stop, then the STRICT walker -> lie-down switch (or R3 now)."""
        # Latch first: from here only zero is published and no kick action can run, whatever the switch does.
        # The lie-down is tried only if its controller is loaded and inactive in the cached list and the switch
        # service is discovered; anything else goes straight to the R3 action (damped drop).
        with lock:
            core.trip(imu_lie.reason)
            kick_legs = kick.active_legs()   # a kick in progress: its controller is the one to switch off
            kick.stop(now, "IMU lie-down")
        states = ctl["states"]
        if args.liedown and (states or {}).get(args.liedown) == "inactive" and switch_cli.service_is_ready():
            req = SwitchController.Request()
            req.activate_controllers, req.deactivate_controllers = lie_switch_request(
                states, legs, args.liedown, args.walker, kick_legs)
            req.strictness = SwitchController.Request.STRICT
            with lock:
                imu_lie.begin_switch(now)
            switch_cli.call_async(req).add_done_callback(on_lie_switch_done)
            print(f"[bridge] IMU LIE-DOWN ({imu_lie.reason}, {state['imu'] and state['imu'].get('reasons')}): "
                  f"STRICT switch {list(req.deactivate_controllers)} -> {args.liedown}, legs off in "
                  f"{args.liedown_wait:g} s; latched", flush=True)
        else:
            why = ("no lie-down controller" if not args.liedown else
                   f"{args.liedown} is {(states or {}).get(args.liedown, 'not loaded')}" if
                   (states or {}).get(args.liedown) != "inactive" else "switch service not discovered")
            print(f"[bridge] IMU LIE-DOWN ({imu_lie.reason}) unavailable ({why}): R3 action now", flush=True)
            lie_r3(now, why)

    def r3_send(now):
        """Send one R3 deactivation (BEST_EFFORT) for the legs active in the cached list plus the walker and the
        kick controller; on a resend also /emergency_stop again. The main loop calls it only with the switch
        service discovered."""
        req = SwitchController.Request()
        req.deactivate_controllers = r3_deactivate_list(ctl["states"], args.walker, legs, args.kick or None)
        req.strictness = SwitchController.Request.BEST_EFFORT
        with r3_lock:
            r3.sent(now)
            tries = r3.tries
        switch_cli.call_async(req).add_done_callback(on_switch_done)
        if tries > 1:
            estop_pub.publish(Empty())
        print(f"[bridge] R3 deactivate {list(req.deactivate_controllers)} (try {tries}, "
              f"service {'ready' if switch_cli.service_is_ready() else 'NOT discovered'})", flush=True)

    def kick_switch(now, token, on, off):
        """One STRICT switch for the kick (in or back). The answer goes to KickPlay with its token, so a late
        answer to an older request is ignored there."""
        req = SwitchController.Request()
        req.activate_controllers, req.deactivate_controllers = list(on), list(off)
        req.strictness = SwitchController.Request.STRICT
        try:
            req.timeout.sec = 1        # manager-side switch deadline, as leg_kick_buttons.py
        except AttributeError:
            pass

        def done(fut, token=token):
            res = fut.result() if fut.done() and not fut.cancelled() and fut.exception() is None else None
            ok = bool(res is not None and res.ok)
            t = time.monotonic()
            print(f"[bridge] KICK switch {off} -> {on} answered ok={ok}", flush=True)
            with lock:
                acts = kick.switch_answer(t, token, ok)
            kick_do(t, acts)

        switch_cli.call_async(req).add_done_callback(done)

    def kick_ask_list(now):
        """A fresh controller list now (a pending one may be lost: drop it)."""
        if ctl["pending"] is not None:
            try:
                list_cli.remove_pending_request(ctl["pending"])
            except Exception:
                pass
            ctl["pending"] = None
        if list_cli.service_is_ready():
            ctl["sent"] = now
            ctl["pending"] = list_cli.call_async(ListControllers.Request())
            ctl["pending"].add_done_callback(on_list_done)

    def kick_do(now, acts):
        """Run KickPlay's actions (ROS calls outside the lock). After an e-stop, park or IMU lie-down nothing but
        the R3 action runs: a late switch answer must never re-stand the robot or start a clip."""
        if not acts:
            return
        with lock:
            blocked = core.estopped or core.parked or (imu_lie is not None and imu_lie.active)
            if blocked:
                kick.stop(now, "e-stop, park or IMU lie-down")
        if blocked:
            acts = [a for a in acts if a[0] == "r3"]
        for act in acts:
            if act[0] in ("switch_in", "switch_out"):
                print(f"[bridge] KICK {kick.id} {act[0]}: STRICT {act[3]} -> {act[2]}", flush=True)
                kick_switch(now, act[1], act[2], act[3])
            elif act[0] == "list":
                kick_ask_list(now)
            elif act[0] == "publish" and clip_pub is not None:
                clip_pub.publish(String(data=act[1]))
                print(f"[bridge] KICK {kick.id} clip {act[1]} published "
                      f"(subscribers {clip_pub.get_subscription_count()})", flush=True)
            elif act[0] == "r3":
                with lock:
                    tripped = core.trip(act[1])
                print(f"[bridge] KICK {kick.id} -> R3 ({act[1]}): {kick.why}", flush=True)
                if tripped:
                    r3_fire(now)
                    save_latch()

    rate = RateLoop(args.rate, time.monotonic())
    ctl_loop = RateLoop(2.0, time.monotonic())        # cached controller states for a fast R3 request
    r3_loop = RateLoop(20.0, time.monotonic())        # while an R3 action awaits confirmation
    r3_wait = {"t": -math.inf}                        # last /emergency_stop republish while undiscovered
    latch_saved = False
    guard_loop = RateLoop(20.0, time.monotonic())
    graph_loop = RateLoop(5.0, time.monotonic())
    save_loop = RateLoop(1.0 / STATE_SAVE_PERIOD_S, time.monotonic())
    saved_state = core.replay_state()
    saver = StateSaver(args.state_file) if args.state_file else None   # the periodic save never blocks this loop
    last_hold = None
    exit_code = 0
    try:
        while rclpy.ok():
            if not thread.is_alive():   # no receiver = no link and no link E-STOP: exit so status shows it
                print("[bridge] FATAL udp receiver gone; exiting (the mux timeout zeroes the walker)",
                      file=sys.stderr, flush=True)
                exit_code = 1
                break
            rclpy.spin_once(node, timeout_sec=min(0.005, rate.period / 4))
            now = time.monotonic()
            # Park (SIGUSR1). fcctl down/stop waits for the PARKED line below before it lowers the robot, so the
            # line must come only after core.park() took effect.
            if park_req.is_set():
                with lock:
                    first = core.park()
                if first:
                    print(f"[bridge] PARKED pid={os.getpid()}: zero only; link E-STOP and fallen cutoff stay armed",
                          flush=True)
            if estop_req.is_set():   # fcctl estop (SIGUSR2): the operator E-STOP over ssh, warm clients
                estop_req.clear()
                with lock:
                    core.trip("operator_ssh")
                print(f"[bridge] SSH E-STOP pid={os.getpid()} ({core.estop_reason}): legs off", flush=True)
                lie_r3(now, "operator E-STOP over ssh during the lie-down")
                r3_fire(now)        # no-op if an R3 action is already running (or done)
                # fcctl estop waits for an "R3 confirmed" line. This one repeats the earlier confirmation
                # (R3Tracker.confirmed is sticky): it is not a fresh controller list.
                if r3.confirmed:
                    print("[bridge] R3 confirmed: already (no leg controller active)", flush=True)
            # R3 action in progress. The deactivation goes out on the first pass after the trip if the switch
            # service is discovered, and again every R3_RETRY_S until a controller list shows no leg active
            # (R3_MAX_TRIES sends at most). Service not discovered: no try is spent; /emergency_stop is republished
            # every R3_ESTOP_REPUB_S instead, with no time limit. The latch file is written on the first pass
            # (and again by on_list_done at confirmation).
            if r3.active:
                if r3.due(now):
                    if switch_cli.service_is_ready():
                        r3_send(now)
                    elif now - r3_wait["t"] >= R3_ESTOP_REPUB_S:   # not discovered yet: no try spent on the void
                        r3_wait["t"] = now
                        estop_pub.publish(Empty())
                        print("[bridge] R3 waiting for the switch_controller service (/emergency_stop republished)",
                              flush=True)
                if not latch_saved:
                    save_latch()
                    latch_saved = True
            elif core.estopped and not latch_saved:   # latched at start (file from before): keep it
                latch_saved = True
            # Controller list poll: 2 Hz normally (a cache, so an R3 request and a kick check need no round trip),
            # 20 Hz while an R3 action awaits confirmation. One request in flight at a time; one unanswered for
            # 2 s is dropped and asked again.
            fast = r3.active and not r3.confirmed
            if ctl["pending"] is not None and now - ctl["sent"] > 2.0:   # lost answer: ask again
                try:
                    list_cli.remove_pending_request(ctl["pending"])
                except Exception:
                    pass
                ctl["pending"] = None
            if (ctl_loop.due(now) or (fast and r3_loop.due(now))) and ctl["pending"] is None \
                    and list_cli.service_is_ready():
                ctl["sent"] = now
                ctl["pending"] = list_cli.call_async(ListControllers.Request())
                ctl["pending"].add_done_callback(on_list_done)
            # Mux graph counts, 5 Hz. Our own emergency /cmd_vel publisher is subtracted, so it cannot stand in
            # for the mux.
            if mux is not None and graph_loop.due(now):
                own = 1 if emergency_pub is not None else 0
                pubs = node.count_publishers("/cmd_vel") - own
                subs = node.count_subscribers(args.topic)
                with lock:
                    mux.on_graph(pubs, subs)
            if args.kick and kick.wants_list and (ctl["pending"] is None or now - ctl["sent"] >= 0.5):
                kick_ask_list(now)
            if guard_loop.due(now):
                imu = safe_summary(health)       # one ImuHealth summary per 50 ms, shared with the acks
                kick_acts, kick_was = [], (kick.id, kick.phase)
                # Kick, in this order: a latch or park ends a running kick first (no switch back); then the
                # newest request (abort / keep-alive or fire for the running id / a new id, checked by
                # kick_refusal against the hold computed on the previous pass); then the phase timers. The
                # actions run after the lock is released (kick_do).
                with lock:
                    if core.estopped:
                        kick.stop(now, "e-stop (%s)" % core.estop_reason)
                    elif core.parked:
                        kick.stop(now, "parked (fcctl down/stop owns the legs)")
                    req = core.take_kick()
                    if req is not None and req[2]:
                        kick_acts += kick.abort(now, req[0])
                    elif req is not None and req[0] == kick.id and kick.running:
                        kick_acts += kick.touch(now, req[0], req[3])
                    elif req is not None:
                        gz = yaw_rate.ack(now, imu)
                        kick_acts += kick.request(now, req[0], req[1], kick_refusal(
                            args.kick or None, args.walker, legs, ctl["states"],
                            None if ctl["t"] is None else now - ctl["t"], core.estopped, core.parked,
                            state["hold"], imu_lie is not None and imu_lie.active, core.still_for(now),
                            gz["wz"] if gz is not None and gz["ms"] <= 200 else None, switch_cli.service_is_ready()),
                            fire=req[3])
                    kick_acts += kick.step(now, clip_pub.get_subscription_count() if clip_pub is not None else 0)
                if (kick.id, kick.phase) != kick_was:
                    print(f"[bridge] KICK {kick.id} {kick.side}: {kick_was[1] if kick_was[0] == kick.id else None} -> "
                          f"{kick.phase}{' (' + kick.why + ')' if kick.why else ''}", flush=True)
                kick_do(now, kick_acts)
                # Holds, then the IMU lie-down. state["hold"] is what the publish step below and the acks use
                # until the next guard pass (50 ms). For ImuLie a running kick counts as an active walker
                # (its controller is driving the legs); a latch or park blocks a new lie-down.
                with lock:
                    state["imu"] = imu
                    if imu_guard is not None:
                        imu_guard.update(now, imu)
                    if mux is not None:
                        mux.check(now, state["since"])
                    state["hold"] = hold_reason()
                    hold = state["hold"]
                    act = None if imu_lie is None else imu_lie.step(
                        now, imu, walker_active(ctl["states"], legs, args.liedown or None) or kick.running,
                        blocked=core.estopped or core.parked)
                # "fire": latch + start lowering, and write the latch file now (the R3 action comes only after the
                # lowering, and a restart in between must find the latch). "r3": the switch went unanswered or the
                # lowering time is over: legs off.
                if act == "fire":
                    lie_start(now)
                    save_latch()
                    latch_saved = True
                elif act == "r3":
                    print(f"[bridge] IMU lie-down -> R3: {imu_lie.why}", flush=True)
                    r3_fire(now)
                if hold != last_hold:
                    print(f"[bridge] hold {last_hold} -> {hold}", flush=True)
                    last_hold = hold
                # Mux lost (MuxGuard.EMERGENCY): for EMERGENCY_S this bridge becomes a second /cmd_vel publisher
                # and sends zero itself, because a walker with no mux in front keeps its last command. The
                # publisher exists only for that window; while it exists /cmd_vel receipts are not counted
                # (on_cmd_vel), so our own zeros cannot clear "mux_stalled".
                if mux is not None:
                    if mux.emergency(now) and emergency_pub is None:
                        print(f"[bridge] MUX LOST ({mux.why}): publishing zero on /cmd_vel for {EMERGENCY_S}s",
                              flush=True)
                        emergency_pub = node.create_publisher(Twist, "/cmd_vel", 10)
                    if emergency_pub is not None:
                        if mux.emergency(now):
                            emergency_pub.publish(twist((0.0, 0.0, 0.0)))   # 20 Hz while the window lasts
                        else:
                            node.destroy_publisher(emergency_pub)
                            emergency_pub = None
            # Publish step (--rate). state["since"] = start of the current run of publishing, for the mux stall
            # test; None while silent.
            if rate.due(now):
                with lock:
                    out = core.tick(now, hold=state["hold"] is not None)
                    if core.publishing:
                        state["since"] = state["since"] if state["since"] is not None else now
                    else:
                        state["since"] = None
                if out is not None:
                    pub.publish(twist(out))
            if args.state_file and save_loop.due(now):
                with lock:
                    current = core.replay_state()
                if current != saved_state:
                    saver.submit(current)
                    saved_state = current
    except (KeyboardInterrupt, Exception) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f"[bridge] spin error {error!r}\n{traceback.format_exc()}", file=sys.stderr, flush=True)
            exit_code = 1
    finally:
        # Exit order: stop the UDP thread's loop, one zero Twist if we were publishing (50 ms for it to leave
        # before the node goes), close the socket, let the saver finish, final replay-state save, then ROS down.
        # Nothing here touches the leg controllers or the latch file: a stopped bridge leaves the legs as they
        # are, and velocity falls to the mux timeout.
        running.clear()
        with lock:
            out = core.shutdown()
        if out is not None:
            try:
                pub.publish(twist(out))
                time.sleep(0.05)
            except Exception:
                pass
        sock.close()
        if saver is not None:
            saver.close()   # a write in progress ends first: the final save below uses the same tmp file
        save_state()
        print("[bridge] exit " + json.dumps(bridge_stats(time.monotonic())), flush=True)
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass
    return exit_code


def _sigterm(*_):
    """SIGTERM as KeyboardInterrupt, so it takes main()'s normal exit path (final zero, state save, exit 0).
    Installed only when run as a script. SIGINT already arrives that way (rclpy's own handlers are off)."""
    raise KeyboardInterrupt


if __name__ == "__main__":
    import signal

    signal.signal(signal.SIGTERM, _sigterm)
    sys.exit(main())

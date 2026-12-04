"""Cmd -> UDP datagram to each robot's Pi (SPEC wire protocol), plus ack/health status.

Stdlib only. One socket for all robots; a listener thread matches acks to robots by
the sender's address. Hard speed ceilings apply here no matter what params say.
Each robot has candidate addresses, best first (candidate_hosts). Packets go to the best one that acked in the
last NOACK_S and to every better-ranked one (so a better address that comes back wins again); when none has acked,
every resolved candidate gets the same packet ("probing") until one acks. The bridge admits the first copy of a seq
and drops the rest as replays; a copy reaching the other robot's bridge is dropped as the wrong robot. An address
may belong to more than one robot's candidates (a stale robots.json udp_host the router gave to the other robot):
the signed ack names its robot. FC_LINK_PROBE=0: the first candidate only.
Packets and acks are HMAC-signed with the shared key in config/link.key
(`python -m fc.robot.keygen`); without a key nothing is sent.

Where it sits: the app loop calls Link.send(cmds) once per tick (30 Hz) with the commands to send and reads
Link.status() for the UI, its health stops and the run log; Link.gyro is the eye's measured yaw between tags.
Entry points: Link (send, estop, stop_all, status, gyro, drain_acks, close); packet / clamp_cmd / packet_ttl /
kick_field (what one datagram holds); candidate_hosts / resolve_host (where it goes).
Threads: "link-acks" (_listen -> handle_ack) and a short-lived "link-resolve-<robot>-<n>" per address lookup;
shared state is under Link._lock. One UDP socket on a free local port (acks come back to it); resolve_host runs
`ssh -G`. Reads the key file (drive_bridge.load_key) and env FC_LINK_PROBE; writes no file.
Security, laptop side (the bridge enforces the rest: SPEC "Wire protocol"): every packet carries an HMAC-SHA256
over all its other fields. `sid` is random per Link (per app process) and `seq` counts up per robot inside it, so
the bridge can drop repeated packets and old sessions; `t` (wall clock) feeds its replay window. An ack counts
only with a valid MAC, this robot's id, this sid and a seq above the last ack accepted.
Units: vx, vy m/s and wz rad/s in the robot body frame; ttl s; status ages s, RTT ms; ack times time.monotonic().
"""
from __future__ import annotations

import ipaddress
import json
import math
import os
import re
import secrets
import socket
import subprocess
import threading
import time
from collections import deque

from .core import CONFIG, Cmd, RobotCfg
from .robot.drive_bridge import VERSION, KeyFileError, load_key, sign, verify

PORT = 9870
CEIL = {"vx": 1.5, "vy": 0.3, "wz": 2.0}  # never exceeded, whatever params say (vx 1.5 = top walker speed cap)
TTL_RANGE = (0.05, 0.5)   # drive_bridge MAX_TTL is 0.5 s (mux timeout)
CONNECTED_AGE_S = 1.0                     # ack younger than this counts as connected
# An ack older than the packet ttl + ZERO_MARGIN_S: the bridge's ttl ran out, so it publishes zero and the walker
# stops (status "zeroed"; App._link_watch then ramps the next command from zero instead of stepping back to speed).
# The margin covers the ack's trip back and its jitter; a walker zeroed for < 0.1 s has barely slowed.
ZERO_MARGIN_S = 0.1
KEY_FILE = CONFIG / "link.key"
TAILSCALE_NET = ipaddress.ip_network("100.64.0.0/10")   # CGNAT range Tailscale uses
LOSS_AFTER_S = 0.5                        # a packet not acked this long after sending counts as lost
ACK_CORE = {"v", "robot", "sid", "ack", "mac", "ok", "imu", "profile", "bridge", "gz"}
GYRO_KEEP = 150                           # measured yaw-rate samples kept per robot (~5 s of acks)
ESTOP_BURST = (5, 0.02)                   # SPEC v1.1: e-stop burst of 5 packets, 20 ms apart
RESOLVE_RETRY_S = 5.0                     # unresolved address / failed send: resolve the host again at most this often
# No ack from any candidate this long: send to all of them. > CONNECTED_AGE_S, so a blip the app already rides out as
# "no link" (zero commands) does not switch addresses; probing only ever carries those zero commands.
NOACK_S = 2.5
KICK_ID_RE = re.compile(r"[A-Za-z0-9_.-]{1,32}")
KICK_SIDES = ("left", "right")


def is_tailscale(addr: str | None) -> bool:
    """True when addr is an IP address in Tailscale's range (status()["tailscale"])."""
    try:
        return addr is not None and ipaddress.ip_address(addr) in TAILSCALE_NET
    except ValueError:
        return False


def resolve_host(host: str) -> str | None:
    """IP for a host or ssh alias. `ssh -G` only evaluates local ssh config (no network)."""
    if not host:
        return None
    try:
        return str(ipaddress.ip_address(host))   # a literal address: no ssh subprocess
    except ValueError:
        pass
    name = host
    try:
        out = subprocess.run(["ssh", "-G", host], capture_output=True, text=True, timeout=3).stdout
        for line in out.splitlines():
            if line.startswith("hostname "):
                name = line.split(None, 1)[1].strip()
                break
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        return socket.gethostbyname(name)
    except OSError:
        return None


def candidate_hosts(robot: RobotCfg, cli: str = "", udp_host: str = "",
                    venue: dict | None = None) -> list[tuple[str, str]]:
    """(via, host) control-address candidates, best first: the app's --udp-host, robots.json udp_host (LAN),
    venues.json mdns, the robots.json ssh host, venues.json tailscale. A host listed twice is kept once."""
    venue = venue if isinstance(venue, dict) else {}
    out: list[tuple[str, str]] = []
    for via, host in (("udp_host", cli), ("udp_host", udp_host), ("mdns", venue.get("mdns")), ("ssh", robot.host),
                      ("tailscale", venue.get("tailscale"))):
        host = str(host or "").strip()
        if host and host not in (h for _, h in out):
            out.append((via, host))
    return out


def _num(v) -> float:
    """v as a finite float; anything else (None, text, NaN, inf) is 0."""
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    return v if math.isfinite(v) else 0.0


def clamp_cmd(cmd: Cmd, params: dict) -> tuple[float, float, float]:
    """Clamp to min(params cap, hard ceiling). NaN/inf -> 0."""
    out = []
    for axis, key in (("vx", "max_vx"), ("vy", "max_vy"), ("wz", "max_wz")):
        cap = min(abs(_num(params.get(key, CEIL[axis]))), CEIL[axis])
        out.append(max(-cap, min(cap, _num(getattr(cmd, axis)))))
    return out[0], out[1], out[2]


def packet_ttl(params: dict) -> float:
    """The ttl every packet carries: params ttl_s within TTL_RANGE (0.25 s default)."""
    return max(TTL_RANGE[0], min(TTL_RANGE[1], _num(params.get("ttl_s", 0.25)) or 0.25))


def kick_field(kick: dict) -> dict:
    """The packet's "kick" value: {"id", "side"} (a kick request) or {"id", "abort": true}. ValueError if malformed."""
    if not isinstance(kick, dict) or not isinstance(kick.get("id"), str) or not KICK_ID_RE.fullmatch(kick["id"]):
        raise ValueError(f"bad kick {kick!r}: id must match {KICK_ID_RE.pattern}")
    if kick.get("abort") is True:
        return {"id": kick["id"], "abort": True}
    if kick.get("side") not in KICK_SIDES:
        raise ValueError(f"bad kick {kick!r}: side must be one of {KICK_SIDES}, or abort true")
    if "fire" in kick:   # false: switch in and hold the kick pose (armed); true: play the clip now
        if not isinstance(kick["fire"], bool):
            raise ValueError(f"bad kick {kick!r}: fire must be true or false")
        return {"id": kick["id"], "side": kick["side"], "fire": kick["fire"]}
    return {"id": kick["id"], "side": kick["side"]}


def packet(key: bytes, robot: str, sid: str, seq: int, cmd: Cmd, params: dict, t: float | None = None,
           estop: bool = False, kick: dict | None = None) -> bytes:
    """Signed datagram. `t` is laptop wall-clock time: the Pi only compares it with earlier
    packets' t (replay window), and wall time keeps increasing across laptop restarts.
    `estop` (SPEC v1.1): all motion fields zero plus "estop": true; the bridge does the R3
    action (leg controllers off, damped drop) and latches until `fcctl.sh ready ... --confirm`.
    `kick` (free kick): a kick request or abort (kick_field); motion fields zero. Never in an e-stop packet."""
    k = None if estop or kick is None else kick_field(kick)
    vx, vy, wz = (0.0, 0.0, 0.0) if estop or k else clamp_cmd(cmd, params)
    ttl = packet_ttl(params)
    msg = {"v": VERSION, "robot": robot, "sid": sid, "seq": seq, "t": round(time.time() if t is None else t, 4),
           "vx": round(vx, 4), "vy": round(vy, 4), "wz": round(wz, 4), "ttl": ttl}
    if estop:
        msg["estop"] = True
    if k:
        msg["kick"] = k
    return sign(key, msg)


def load_link_key(path=KEY_FILE) -> tuple[bytes | None, str | None]:
    """(key, None), or (None, why) when the key file cannot be used; Link then sends nothing (auth missing_key)."""
    try:
        return load_key(str(path)), None
    except KeyFileError as e:
        return None, str(e)


class Link:
    """The sender and the ack bookkeeping for every robot. send() / estop() run on the caller's thread, acks
    arrive on the listener thread, status() / gyro() / drain_acks() are safe from any thread.

    Per robot (self._st[id], under _lock): cands = candidate addresses, best first, each with its resolved ip, the
    time of its last ack and its last error; t0 = time of the first send; seq (last sequence number used), sent,
    acks; last_ack_seq (an ack at or below it is ignored); rtts (the last 200 round trips, ms); bad_acks; what
    the last good ack reported (imu, profile, bridge, estopped, extra); gz = measured yaw samples.
    Which address gets a packet (_pick, every send): the best candidate that acked within NOACK_S and every
    better-ranked one; before any ack the first resolved candidate alone, for NOACK_S; after that all of them
    ("probing") until one acks."""

    def __init__(self, robots: list[RobotCfg], params: dict, port: int = PORT, resolve=resolve_host,
                 key_file=KEY_FILE, udp_hosts: dict[str, str] | None = None,
                 hosts: dict[str, list[tuple[str, str]]] | None = None, probe: bool | None = None):
        """`hosts`: per robot (via, host) candidates, best first (candidate_hosts). Robots missing from it get
        `udp_hosts` (robots.json "udp_host", e.g. the Pi's LAN IP), then the ssh host. `probe` (default: env
        FC_LINK_PROBE != "0") False: the first candidate only, the single-address link of before Dec 3."""
        self.params, self.port = params, port
        self.robots = {r.id: r for r in robots}
        self.udp_hosts = {k: v for k, v in (udp_hosts or {}).items() if v}
        self.probe = os.environ.get("FC_LINK_PROBE", "1") != "0" if probe is None else probe
        self.key, self.key_error = load_link_key(key_file)
        self.sid = secrets.token_hex(8)   # new sender session per process; the bridge resumes on it
        self._lock = threading.Lock()
        cands = {r.id: (hosts or {}).get(r.id) or candidate_hosts(r, udp_host=self.udp_hosts.get(r.id, ""))
                 for r in robots}
        cands = {rid: c if self.probe else c[:1] for rid, c in cands.items()}
        self._st = {r.id: {"cands": [{"via": via, "host": h, "ip": None, "ack_t": None, "error": None}
                                     for via, h in cands[r.id]],
                           "t0": None,   # first packet sent: the first candidate alone gets NOACK_S to answer
                           "error": None if cands[r.id] else "no host", "extra": {},
                           "rtts": deque(maxlen=200),
                           "seq": 0, "sent": 0, "acks": 0, "last_ack_t": None, "rtt_ms": None, "last_ack_seq": 0,
                           "bad_acks": 0, "bad_ack_t": None, "estop_sent": 0, "estopped": None,
                           "imu": None, "profile": None, "bridge_ok": None, "bridge": None, "last_cmd": [0.0, 0.0, 0.0],
                           "gz": deque(maxlen=GYRO_KEEP), "gz_n": -1} for r in robots}
        self._sent_t: dict[str, dict[int, list]] = {r.id: {} for r in robots}   # seq -> [t_sent, acked]
        self._by_addr: dict[str, set[str]] = {}   # address -> the robots with a candidate there
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))   # any free local port: the bridge replies to the sender's address
        self.sock.settimeout(0.2)
        self._stop = False
        self.ack_log: list[dict] = []  # drained by the app into the run log
        self._resolve = resolve
        self._resolving: set[tuple[str, int]] = set()   # (robot, candidate index) with a resolve in flight
        self._resolve_t: dict[str, float] = {}           # monotonic time of each robot's last resolve round
        threading.Thread(target=self._listen, daemon=True, name="link-acks").start()
        for rid in self.robots:
            self._retry_resolve(rid, time.monotonic(), every=True)

    def _resolve_one(self, rid: str, i: int) -> None:
        """Resolve one candidate (blocking: ssh -G + DNS, seconds for an unanswered .local). A new address replaces
        the old one for acks too; a failed lookup keeps the old one."""
        c = self._st[rid]["cands"][i]
        try:
            ip = self._resolve(c["host"])
        except Exception:  # noqa: BLE001 - a resolver bug must not kill the thread; retried later
            ip = None
        with self._lock:
            self._resolving.discard((rid, i))
            st = self._st[rid]
            if ip:
                old = c["ip"]
                if old != ip:
                    c["ip"], c["ack_t"] = ip, None
                    self._by_addr.setdefault(ip, set()).add(rid)
                    if old and not any(x["ip"] == old for x in st["cands"]):
                        self._by_addr.get(old, set()).discard(rid)
                        if not self._by_addr.get(old):
                            self._by_addr.pop(old, None)
                c["error"], st["error"] = None, None
            else:
                c["error"] = "cannot resolve"
            if not any(x["ip"] for x in st["cands"]):
                st["error"] = "cannot resolve " + ", ".join(x["host"] for x in st["cands"])

    def _retry_resolve(self, rid: str, now: float, every: bool = False) -> None:
        """Resolve in the background (never on the 30 Hz loop): candidates that did not resolve yet (Wi-Fi not up),
        or with `every` all of them (a send error or probing: the address may have changed, DHCP or a Wi-Fi rejoin).
        At most one round per RESOLVE_RETRY_S per robot and one lookup in flight per candidate."""
        with self._lock:
            if now - self._resolve_t.get(rid, -math.inf) < RESOLVE_RETRY_S:
                return
            self._resolve_t[rid] = now
            todo = [i for i, c in enumerate(self._st[rid]["cands"])
                    if (every or c["ip"] is None) and (rid, i) not in self._resolving]
            self._resolving.update((rid, i) for i in todo)
        for i in todo:
            threading.Thread(target=self._resolve_one, args=(rid, i), daemon=True,
                             name=f"link-resolve-{rid}-{i}").start()

    @staticmethod
    def _pick(st: dict, now: float, probe: bool) -> tuple[list[dict], list[dict], bool, dict | None]:
        """(resolved candidates deduplicated by address, best first; the ones to send to; probing; the one in use:
        the best that acked in NOACK_S, else the first resolved). Answering: it and every better-ranked one get the
        packet. Caller holds the lock."""
        up: list[dict] = []
        for c in st["cands"]:
            if c["ip"] and all(c["ip"] != u["ip"] for u in up):
                up.append(c)
        for i, c in enumerate(up):
            if c["ack_t"] is not None and now - c["ack_t"] < NOACK_S:
                return up, up[:i + 1], False, c
        if not probe or st["t0"] is None or now - st["t0"] < NOACK_S:
            return up, up[:1], False, (up[0] if up else None)
        return up, up, True, (up[0] if up else None)

    # ---- sending -----------------------------------------------------------
    def send(self, cmds: dict[str, Cmd], estop: set[str] | frozenset = frozenset(),
             kicks: dict[str, dict] | None = None) -> None:
        """One packet per robot in `cmds` to its chosen address(es); robots in `estop` get an e-stop packet
        instead, sent to every resolved candidate (more reach is the safe direction). `kicks` {robot: kick request
        or abort} adds the "kick" key to that robot's packet (motion zero; never with an e-stop)."""
        if self.key is None:   # unsigned packets would be dropped by the bridge
            return
        now, wall = time.monotonic(), time.time()
        for rid, cmd in cmds.items():
            st = self._st.get(rid)
            if st is None:
                continue
            stop = rid in estop
            with self._lock:
                up, to, probing, _cur = self._pick(st, now, self.probe)
                if stop:
                    to = to + [c for c in up if c not in to]
                # lookups only for names ranked above the last address sent to (none settled: all of them)
                top = st["cands"].index(to[-1]) if to else len(st["cands"])
                unresolved = any(c["ip"] is None for c in st["cands"][:top])
                if to:
                    if st["t0"] is None:
                        st["t0"] = now
                    # one seq = one datagram, the same bytes to every target: the bridge takes the first copy it
                    # hears and drops the others as replays. The send time is kept (128-256 newest) for RTT / loss.
                    st["seq"] += 1
                    seq = st["seq"]
                    sent = self._sent_t[rid]
                    sent[seq] = [now, False]
                    if len(sent) > 256:
                        for k in sorted(sent)[:-128]:
                            del sent[k]
                    targets = [(c, c["ip"]) for c in to]
            if not to:
                if unresolved:
                    self._retry_resolve(rid, now)
                continue
            kick = None if stop else (kicks or {}).get(rid)
            data = packet(self.key, rid, self.sid, seq, cmd, self.params, wall, estop=stop, kick=kick)
            done, failed = [], []
            for c, ip in targets:   # one unreachable candidate (Tailscale down) must not stop the others
                try:
                    self.sock.sendto(data, (ip, self.port))
                    done.append(c)
                except OSError as e:
                    failed.append((c, f"send: {e}"))
            with self._lock:
                for c in done:
                    c["error"] = None
                for c, err in failed:
                    c["error"] = err
                if done:
                    st["sent"] += 1
                    st["error"] = None
                    st["last_cmd"] = [0.0, 0.0, 0.0] if stop or kick else list(clamp_cmd(cmd, self.params))
                    if stop:
                        st["estop_sent"] += 1
                else:
                    st["error"] = failed[-1][1]
            if failed or probing or unresolved:
                self._retry_resolve(rid, now, every=bool(failed or probing))

    def stop_all(self, burst: int = 3) -> None:
        """Zero-speed packets to every robot, `burst` in a row (a datagram may be lost). Not the E-STOP: legs stay on."""
        zero = {rid: Cmd.stop() for rid in self.robots}
        for _ in range(burst):
            self.send(zero)

    def estop(self, robots=None, burst: int = ESTOP_BURST[0], gap_s: float = ESTOP_BURST[1]) -> list[str]:
        """Signed e-stop burst to `robots` (default: all). Blocks for (burst-1)*gap_s. Returns the
        robots it was addressed to (sending needs the key and a resolved address)."""
        ids = [r for r in (robots or list(self.robots)) if r in self._st]
        for i in range(burst):
            self.send({rid: Cmd.stop("estop") for rid in ids}, estop=set(ids))
            if i + 1 < burst:
                time.sleep(gap_s)
        return ids

    # ---- acks --------------------------------------------------------------
    def _listen(self) -> None:
        """Listener thread: every datagram on the socket goes to handle_ack with its sender's address and arrival
        time. The socket's 0.2 s timeout lets it notice close()."""
        while not self._stop:
            try:
                data, (ip, _port) = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                if self._stop:
                    return
                time.sleep(0.05)
                continue
            self.handle_ack(data, ip, time.monotonic())

    def handle_ack(self, data: bytes, ip: str, now: float) -> str | None:
        """Verify and parse one reply; returns the robot id it belonged to (or None). The robot is the one the
        signed reply names, if it has a candidate at this address (an address can be more than one robot's)."""
        if self.key is None:
            return None
        try:
            msg = json.loads(data)
            seq = int(msg["ack"])
        except (ValueError, KeyError, TypeError):
            return None
        with self._lock:
            # whose ack: the robot the reply names, if it has a candidate at this address; a reply naming anyone
            # else is tried against the address's only robot, fails the check below and counts as its bad ack
            rids = self._by_addr.get(ip) or set()
            rid = msg.get("robot") if msg.get("robot") in rids else (next(iter(rids)) if len(rids) == 1 else None)
            if rid is None:
                return None
            st = self._st[rid]
            # authentic = a valid MAC over every field, this robot's id, and this process's session id
            if not (verify(self.key, msg) and msg.get("robot") == rid and msg.get("sid") == self.sid):
                st["bad_acks"] += 1
                st["bad_ack_t"] = now
                return None
            if seq <= st["last_ack_seq"]:   # duplicate/replayed ack: no liveness credit
                return None
            st["last_ack_seq"] = seq
            st["acks"] += 1
            st["last_ack_t"] = now
            for c in st["cands"]:
                if c["ip"] == ip:
                    c["ack_t"] = now
            rec = self._sent_t[rid].get(seq)
            if rec is not None:
                rec[1] = True
                st["rtt_ms"] = round((now - rec[0]) * 1000, 1)
                st["rtts"].append(st["rtt_ms"])
            if isinstance(msg.get("imu"), dict):
                st["imu"] = msg["imu"]
            if msg.get("profile"):
                st["profile"] = str(msg["profile"])
            st["bridge_ok"] = msg.get("ok")
            if isinstance(msg.get("estopped"), bool):   # SPEC v1.1; older bridges omit it (None)
                st["estopped"] = msg["estopped"]
            if isinstance(msg.get("bridge"), dict):
                st["bridge"] = msg["bridge"]
            self._note_gyro(st, msg.get("gz"), now)
            # Fields newer bridges add (imu_hold, mux, ...) are kept as-is for the UI and run log.
            st["extra"] = {k: v for k, v in msg.items() if k not in ACK_CORE}
            self.ack_log.append({"r": rid, "ack": seq, "rtt": st["rtt_ms"]})
            if len(self.ack_log) > 1000:
                del self.ack_log[:500]
        return rid

    @staticmethod
    def _note_gyro(st: dict, gz, now: float) -> None:
        """Ack "gz" (drive_bridge.YawRate; bridges before Nov 25 omit it) -> (t, yaw, wz) on this clock.
        Sample time = ack receipt - sample age at the ack - half the round trip (the ack's one-way trip)."""
        if not isinstance(gz, dict):
            return
        try:
            yaw, wz, n, ms = float(gz["yaw"]), float(gz["wz"]), int(gz["n"]), float(gz["ms"])
        except (KeyError, TypeError, ValueError):
            return
        if not (math.isfinite(yaw) and math.isfinite(wz) and math.isfinite(ms)) or not 0 <= ms < 1000:
            return
        if n < st["gz_n"]:          # bridge restarted: its integral starts over
            st["gz"].clear()
        elif n == st["gz_n"]:       # no new IMU sample since the previous ack
            return
        st["gz_n"] = n
        t = now - ms / 1000 - (st["rtt_ms"] or 0.0) / 2000
        if st["gz"] and t <= st["gz"][-1][0]:
            return
        st["gz"].append((t, yaw, wz))

    def gyro(self, rid: str) -> list[tuple[float, float, float]]:
        """Measured yaw-rate samples (t monotonic, integrated world yaw rad, body wz rad/s), oldest first."""
        with self._lock:
            st = self._st.get(rid)
            return list(st["gz"]) if st else []

    def drain_acks(self) -> list[dict]:
        """The accepted acks since the last call ({r, ack, rtt}), for the run log; empties the list."""
        with self._lock:
            out, self.ack_log = self.ack_log, []
        return out

    def status(self) -> dict[str, dict]:
        """Per robot, for the UI, the app's health stops and the run log: the address in use and every candidate;
        auth (ok | missing_key | bad_ack = a bad ack newer than the last good one); connected (a good ack within
        CONNECTED_AGE_S); zeroed (no ack within ttl + ZERO_MARGIN_S, or the bridge reports a hold: the walker gets
        zero); ack_age s; rtt_ms and its p95 over the last 200 acks; loss (share of the kept packets older than
        LOSS_AFTER_S that were never acked; None under 10); and what the bridge last reported (imu, profile, hold,
        imu_hold, mux_ok, estopped, bridge, extra)."""
        now = time.monotonic()
        out = {}
        zero_age = packet_ttl(self.params) + ZERO_MARGIN_S
        with self._lock:
            for rid, st in self._st.items():
                age = None if st["last_ack_t"] is None else round(now - st["last_ack_t"], 3)
                if self.key is None:
                    auth = "missing_key"
                elif st["bad_ack_t"] is not None and (st["last_ack_t"] is None or st["bad_ack_t"] > st["last_ack_t"]):
                    auth = "bad_ack"
                else:
                    auth = "ok"
                rtts = sorted(st["rtts"])
                window = [a for t, a in self._sent_t[rid].values() if now - t > LOSS_AFTER_S]
                bridge = st["bridge"] if isinstance(st["bridge"], dict) else {}
                extra = st["extra"]
                hold = extra.get("hold", bridge.get("hold"))
                _up, _to, probing, cur = self._pick(st, now, self.probe)
                use = cur or (st["cands"] or [{"via": "ssh", "host": "", "ip": None}])[0]
                out[rid] = {"host": use["host"], "via": use["via"], "addr": use["ip"], "error": st["error"],
                            "tailscale": is_tailscale(use["ip"]), "probing": probing,
                            "candidates": [{"via": c["via"], "host": c["host"], "ip": c["ip"], "error": c["error"],
                                            "ack_age": None if c["ack_t"] is None else round(now - c["ack_t"], 3)}
                                           for c in st["cands"]],
                            "rtt_p95_ms": rtts[min(len(rtts) - 1, int(0.95 * len(rtts)))] if rtts else None,
                            "loss": round(1 - sum(window) / len(window), 3) if len(window) >= 10 else None,
                            "hold": hold,                                            # why the bridge sends zero
                            "imu_hold": extra.get("imu_hold", bridge.get("imu_hold")),
                            "mux_ok": extra.get("mux_ok"), "extra": extra,
                            "estopped": st["estopped"], "estop_sent": st["estop_sent"],
                            "auth": auth, "auth_error": self.key_error, "bad_acks": st["bad_acks"],
                            "connected": age is not None and age < CONNECTED_AGE_S,
                            # the walker is getting zero, not our command: its ttl ran out or the bridge holds
                            "zeroed": age is None or age > zero_age or bool(hold),
                            "ack_age": age, "rtt_ms": st["rtt_ms"], "imu": st["imu"],
                            "profile": st["profile"], "bridge_ok": st["bridge_ok"], "bridge": st["bridge"], "seq": st["seq"], "sent": st["sent"],
                            "acks": st["acks"], "last_cmd": st["last_cmd"],
                            "gyro_age": round(now - st["gz"][-1][0], 3) if st["gz"] else None}
        return out

    def close(self) -> None:
        """Stop the listener thread and close the socket."""
        self._stop = True
        try:
            self.sock.close()
        except OSError:
            pass

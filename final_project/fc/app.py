"""Pupper FC v1 laptop app: one 30 Hz loop + a stdlib HTTP UI.

    cd final_project && python -m fc.app --source sim
    python -m fc.app --source camera [--video FILE|DIR|synthetic] [--robots blue] [--port 8800]

World (Sim or Eye) -> Coach (1v1 tasks) -> Brain.decide per active robot -> Cmd -> brain.shape -> Sim.step or Link.send
-> run log. Every test is a named mode with its own run folder (see runlog.py). Stop is always
immediate. Core (this file, link.py, runlog.py) is stdlib only; the camera source needs OpenCV.
A broken fc.brain / fc.sim import stops the app: there is no fallback controller.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import random
import re
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
from collections import deque
from dataclasses import asdict, fields, is_dataclass, replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .brain import Brain, Coach, TiltThrottle, shape
from .brain import DEFAULTS as BRAIN_DEFAULTS
from .core import CONFIG, Cmd, RobotCfg, World, load_field, load_params, wrap
from .link import CEIL, ESTOP_BURST as LINK_ESTOP_BURST, Link, candidate_hosts, resolve_host
from .media import CamFeed, Recorder
from . import goals as GOALS
from . import ops as OPS
from .play import (AUTO_AFTER_ROLL, AUTO_RESETS, FLOW_CHOICES, FLOW_DEFAULTS, FLOW_LIMITS, JOBS, KICK_TERMINAL, PAW,
                   RESTART_MODES, AutoPlay, MatchFlow, Ticker, Warmup, action_label, banners, calibration_note, down_failed,
                   estop_view, health, safety_banners, robot_state, PHASE_FRESH_S)
from .play import name as team_name
from .runlog import RUNS, Metrics, RunLog, list_runs
from .sim import Sim
from .sim import SIM_DEFAULTS

# Notes for readers (kept out of the module docstring: main() prints that as the --help text).
# Map of this file:
#   constants and small pure helpers: param limits, stack options, ssh settings, timeouts
#   pipeline analysis: analyze_step / analyze_deadman (the step and deadman test reports), ball_crossing
#   draw_field_jpeg (the /frame.jpg overlay); ShotCounter (camera: goal-line referee and the goalie test's shots)
#   class App: __init__ (all state), tick (one loop pass), _decide (one robot's command; the two kinds of stop),
#     field / goals / ball / calibration, test and match bookkeeping (_check_test, _flow_tick, _begin, _finish),
#     commands from the UI (action, _play_action), stops (stop, estop), params and presets, robot ops over ssh
#     (robot_op and its workers, the status / battery watchers), state for the UI (state, play_state)
#   HTTP (make_handler, serve) and main
# Threads: "fc-loop" runs App.tick at loop_hz and is the only place a non-zero command is sent; the HTTP server
# gives each request its own thread (App.action / state / robot_op / ...); each robot op, background status or
# battery read, e-stop over ssh, e-stop burst tail, run-summary write, sim_eval and app restart is a daemon thread.
# App.lock (re-entrant) guards App state. tick holds it for the whole pass, so work under it must be short: ssh and
# the eye's re-fit run outside it.
# Files: reads fc/config (params.json, field.json, robots.json, venues.json, presets/, ball files); writes
# fc/runs/<run>/ through runlog.py (+ overhead.mp4 through media.Recorder), presets, field.json (size, goal edit,
# ball radius) and the ball / robot colour files.
# Units: SI, field frame for poses, body frame for commands (core.py). Times in this file's logic are laptop
# time.monotonic() seconds; the clock strings in messages are wall time.
HERE = Path(__file__).parent
UI = HERE / "ui"
PRESETS = CONFIG / "presets"
FINAL_PROJECT = HERE.parent

# Fallbacks for knobs params.json should carry (proposed for merge 2026-11-23). params.json wins;
# delete entries here once they are in params.json.
PARAM_FALLBACKS = {
    "test_timeout_s": 45.0,     # push_ball / goalie / goto give up after this
    "match_s": 300.0,           # match length
    "goalie_shot_s": 5.0,       # sim goalie: a new shot this often (no goal by then = saved)
    "eye_cal_max_px": 3.0,      # field fit accepted below this RMS (px at 1920); a 0.5x ultra-wide phone lens fits ~5 px
    "eye_pose_max_px": 3.0,     # camera pose re-solve accepted below this RMS (px at 1920)
    "stale_stop_s": 0.5,        # robot observation older than this -> stop that robot (not in drive)
    "teleop_timeout_s": 0.4,    # drive: no key update for this long -> stop
    "step_s": 2.0,              # step: how long the open-loop command is held
    "step_settle_s": 1.5,       # step: zero command afterwards before the final pose is read
    "deadman_vx": 0.10,         # deadman: walking speed before the app goes silent
    "deadman_drive_s": 2.0,     # deadman: walk this long first
    "deadman_mute_s": 2.0,      # deadman: send nothing for this long (bridge ttl must stop the robot)
    "eye_floor_size": 0.15875,  # corner tag black square side, m (Tej, 2026-11-20)
    "eye_tag_height": 0.24,     # floor -> robot tag while standing, m (Tej, 2026-11-20)
    "eye_fit_measured_field": False,  # Fit field: corner tag centres on field.json's measured rectangle (fixes the lens angle)
    "eye_field_tag_height": 0.0,  # floor -> corner/floor tags (raised on the fence), m; eye_field_tag_height_<id> overrides
    "eye_tag_offset_x": 0.065,  # robot tag centre ahead of body centre, m
    "eye_yaw_offset_deg": 0.0,  # add if the tag top does not point at the nose (Tej used -180)
    "eye_latency_s": 0.12,      # glass-to-python delay
    **FLOW_DEFAULTS,            # Play screen match flow (see play.py)
    "restart_mode": "ball_rest",  # after a goal: resume when the ball rests anywhere | walk to kickoff spots
    "record": 1,                # camera source: write each run's overhead video to <run>/overhead.mp4
    "rec_fps": 15.0,
    "shot_vmin": 0.3,           # camera goalie: ball speed toward our goal that can be a shot (ShotCounter)
    "shot_horizon_s": 4.0,      # ...predicted to reach the goal line within this
    "shot_mouth_margin": 0.1,   # ...inside the mouth widened by this on each side
    "shot_end_s": 0.3,          # ...and over once off target this long (saved / missed)
}
# Hard limits for live edits. Speed ceilings mirror link.CEIL (the hard cap on every packet).
LIMITS = {
    "loop_hz": (5, 60), "max_vx": (0.0, CEIL["vx"]), "max_vy": (0.0, CEIL["vy"]), "max_wz": (0.0, CEIL["wz"]),
    "accel_vx": (0.05, 5.0), "accel_wz": (0.1, 20.0), "ttl_s": (0.05, 0.5),
    "test_timeout_s": (1, 1800), "goalie_shot_s": (1, 30), "eye_cal_max_px": (1, 10), "eye_pose_max_px": (1, 10), "match_s": (10, 3600), "goto_tol_m": (0.02, 1.0),
    "stale_stop_s": (0.1, 2.0), "teleop_timeout_s": (0.1, 2.0),
    "step_s": (0.2, 10.0), "step_settle_s": (0.5, 5.0),
    "deadman_vx": (0.03, 0.2), "deadman_drive_s": (0.5, 5.0), "deadman_mute_s": (0.5, 5.0),
    "eye_floor_size": (0.03, 0.5), "eye_tag_height": (0.0, 0.5), "eye_field_tag_height": (0.0, 1.0),
    "eye_tag_offset_x": (-0.3, 0.3), "eye_yaw_offset_deg": (-360, 360), "eye_latency_s": (0.0, 1.0),
    "act_lag_s": (0.0, 1.0), "decel_vx": (0.0, 5.0), "decel_wz": (0.0, 20.0), "fast_yaw_bias_deg": (-30.0, 30.0),
    "wall_margin_m": (0.10, 0.6), "wall_brake": (0.2, 3.0), "aggression": (0.0, 1.0),
    "max_alat": (0.0, 3.0), "dribble_side_m": (0.0, 0.2), "gait_up_s": (0.0, 5.0), "gait_min_fast_s": (0.0, 5.0),
    "goto_db_deg": (0.0, 20.0), "yaw_tau_s": (0.0, 1.0),
    "spin_deg": (0.0, 175.0), "vy_vx_max": (0.0, 1.5), "carrot_blend_deg": (0.0, 60.0),
    "fast_gate_deg": (0.0, 90.0),
    "gk_sweep_v": (0.0, 0.5), "opp_gap_m": (-0.1, 0.3), "opp_push_v": (0.0, 0.4), "opp_ball_gap_m": (-0.2, 0.1),
    "aim_open_m": (0.0, 0.4), "gk_lag_s": (0.0, 1.0), "gk_commit": (0.3, 1.5),
    "end_along": (0.0, 1.0), "aim_cone_deg": (0.0, 80.0),
    "shot_vx": (0.0, 0.45),   # trot only: at most gait_lo (brain._shot)
}
LIMITS.update(FLOW_LIMITS, record=(0, 1), rec_fps=(2, 30))
LIMITS.update(shot_vmin=(0.05, 3.0), shot_horizon_s=(0.5, 10.0), shot_mouth_margin=(0.0, 0.5), shot_end_s=(0.1, 2.0),
              ball_decel=(0.0, 3.0))
CHOICES = {"role_mode": ["auto", "attack", "defend"], "restart_mode": RESTART_MODES, **FLOW_CHOICES,
           "gait_mode": ["auto", "trot", "gallop"]}   # brain gait as a decision (brain._gallop)
TESTS = ["drive", "goto", "step", "deadman", "push_ball", "goalie", "match", "sim_eval", "autoplay"]   # test.run names
ONE_ROBOT_TESTS = {"drive", "goto", "step", "deadman", "push_ball", "goalie", "autoplay"}   # the other robots idle
# Modes in which a Brain makes the commands: its ramp memory is told what really went out (tick), and a re-armed
# robot gets the rejoin hold (_rejoin_hold). "play" = free play, "warmup" = the show warm-up; the rest are TESTS.
BRAIN_MODES = {"play", "goto", "push_ball", "goalie", "match", "autoplay", "warmup"}
# Sim scenario each test starts from (sim source only; the UI can override).
SIM_SCENARIO = {"push_ball": "attack_solo", "goalie": "shot_on_goal", "match": "kickoff", "autoplay": "attack_solo"}
SIM_HUMAN_S = 3.0      # sim autoplay: the "please roll the ball out" banner is up this long before the sim person does it
# What App.robot_op accepts (POST /robot and the robot.* ops): fcctl.sh commands on the Pi, plus the local stage.sh.
ROBOT_OPS = ["status", "ready", "getup", "down", "start", "stop", "bridge_start", "bridge_stop", "imu_test", "stage",
             "battery"]
CONFIRM_OPS = {"start", "ready", "getup"}          # may home the legs / stand the robot up
REARM_OPS = {"ready", "getup"}                     # stand the robot and clear an e-stop latch (fcctl ready path)
STREAM_PHASES = ("starting", "homed", "standing", "ready")   # fcctl ready progress lines that are also status phases
REJOIN_HOLD_S = 2.0       # after a re-arm the robot holds zero this long before play (the match is not paused)
LINK_BACK_HOLD_S = 0.5    # link back after a drop: zero this long, then motion restarts from zero through the ramp
# A playing robot with no link this long pauses the match. Shorter drops (a Wi-Fi roam, a Tailscale re-path on
# eduroam) only hold that robot at zero; play goes on by itself when the link returns (owner Dec 3: no hair trigger;
# before, any 1 s gap paused the match and needed Resume + the countdown).
LINK_PAUSE_S = 5.0
ALWAYS_OPS = {"stop", "down"}                      # never refused by a running op
PROFILES_DIR = HERE / "robot" / "profiles"
HOST_RE = re.compile(r"[A-Za-z0-9_.@-]{1,253}")   # robots.json host: [user@]name, no shell or ssh-option chars
# ssh to the Pi: fail in ~15 s when Wi-Fi drops mid-op (keepalives), so a running op never blocks the next
# Ready for its whole timeout; never prompt (BatchMode). Never a shared connection: ~/.ssh/config gives mts
# ControlMaster auto / ControlPersist 600, and an op riding a dead master (after a power cut or Wi-Fi drop) hung for
# up to 120 s, ConnectTimeout does not apply to it (Dec 2 timeout audit risk 2). Cost: one handshake per op.
# accept-new: a robot's first key at a new venue address is recorded (BatchMode cannot answer the prompt, so the
# fallback hosts failed until someone ran `ssh pi@<addr> true` by hand); a CHANGED key still fails.
SSH_OPTS = ("-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",
            "-o", "ControlMaster=no", "-o", "ControlPath=none", "-o", "StrictHostKeyChecking=accept-new")
SSH_PROBE_S = 3.0   # the robots.json ssh host must accept a connection this fast, else the robot's LAN/mDNS address is used
IMU_TEST_S = (1, 900)   # imu_test: seconds allowed
IMU_MODES = ("auto", "bno", "ros")   # imu_test --mode values passed on to fcctl
IMU_CONDITION_RE = re.compile(r"[a-z0-9_]{1,24}")
# The Pi times out first, with its own message: a killed ssh can leave a half-done step (standing, no bridge).
# start: fcctl start waits up to 160 s for READY. ready/getup on a homed stack (fcctl ready, worst case): tilt gate
# 25 + controller list 3 x 25 + stand >= 3 tries x 25 (or 10 s of fast refusals) + settle 3 + IMU at rest 30 + bridge
# ~5 + final check 3 x 25 (+ topology 15) ~ 255 s < 300 (Home = start path, ~170 s). down: lowering ~4 s + 5 rosq
# runs x 25 + stop's process waits (5 + 5 + 30) ~ 170 s worst, ~40 s typical. The UI waits 330 s for any op.
OP_TIMEOUT_S = {"start": 180, "stage": 120, "ready": 300, "getup": 300, "down": 150}
ESTOP_SSH_OPS = ("ready", "start", "getup")   # an op in flight that E-STOP cancels (and backs with fcctl estop)
ESTOP_SSH_TIMEOUT_S = 120   # fcctl estop: latch + kill < 1 s, bridge <= 3 s, then stop (homing) or 3 rosq runs
CAM_URL_RE = re.compile(r"https?://[A-Za-z0-9_.\-]+(:\d{1,5})?(/[A-Za-z0-9_./\-]*)?")
STEP_PRE_S = 0.7                                   # step: still before the command (start pose)
DEADMAN_PRE_S = 0.5                                # deadman: still before the walk
PRESET_NAME_RE = re.compile(r"[A-Za-z0-9_\-]{1,40}")
# Stack options a preset's "_stack" passes to fcctl ready/start (SPEC v1.1), allowlisted.
STACK_SPEED_CAP = (0.30, 1.50)                    # = robot/stack_overlay.py SPEED_CAP_RANGE
STACK_HEADING_HOLD = ("on", "off")
STACK_KICK = ("on", "off")                         # the leg-kick controller (free kick), loaded inactive
STOCK_SPEED_CAP = 0.49                             # walker cap without --speed-cap
STACK_BACK_CAP = (0.30, 0.60)                      # = robot/stack_overlay.py BACK_CAP_RANGE (walker max_vx_backward)
ESTOP_RESEND_S = 3.0                               # after the burst, resend e-stop each tick until an ack confirms it
ESTOP_SSH_AFTER_S = 1.0                            # an operator E-STOP no ack confirmed by then also goes over ssh
KICKOFF_ABSENT_S = 3.0     # a playing robot not seen this long is gone (a tag blip is shorter): the kickoff stops
                           # waiting for it; no playing robot seen this long pauses a match (camera lost)
KICK_ABORT_S = 3.0         # a kick the flow no longer wants: send abort until the robot reports it over, at most this
SIM_FK_PLACE_S = 1.0       # sim free kick: the operator places the ball this long after the kicker stops
SIM_FK_GO_S = 8.0          # ...and presses KICK once the kicker is armed (in the kick pose), at most this long after
SIM_FK_END_S = 2.5         # ...and END FREE KICK this long after the result, once the kicker's walker is back


def _dur(s: float) -> str:
    """180 -> "3 min", 90 -> "1.5 min", 20 -> "20 s" (pause auto-end wording)."""
    s = float(s)
    return f"{s / 60:g} min" if s >= 60 else f"{s:g} s"


def auto_args(body: dict, num) -> dict:
    """autoplay test arguments (UI / ctl / op) -> AutoPlay keywords; ValueError on a bad one."""
    out = {"minutes": num(body, "minutes", 10.0, 0.0, 240.0),
           "reset_vx": num(body, "reset_vx", 0.15, 0.05, 0.3)}
    for k, choices, default in (("reset", AUTO_RESETS, "centre"), ("after_roll", AUTO_AFTER_ROLL, "centre")):
        v = body.get(k) or default
        if v not in choices:
            raise ValueError(f"{k} must be one of {list(choices)}")
        out[k] = v
    alt = body.get("alternate", True)
    if not isinstance(alt, bool):
        raise ValueError("alternate must be true or false")
    out["alternate"] = alt
    return out


def validate_stack(raw) -> tuple[dict, list[str]]:
    """Preset "_stack" -> ({speed_cap: float, back_cap: float, heading_hold: on|off, kick: on|off} subset, errors)."""
    if raw is None:
        return {}, []
    if not isinstance(raw, dict):
        return {}, ["_stack must be an object like {\"speed_cap\": 0.8, \"heading_hold\": \"on\"}"]
    ok, errors = {}, []
    for k, v in raw.items():
        if k == "speed_cap":
            lo, hi = STACK_SPEED_CAP
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
                errors.append(f"_stack.speed_cap must be a number in [{lo}, {hi}]")
            else:
                ok[k] = round(float(v), 2)
        elif k == "back_cap":
            lo, hi = STACK_BACK_CAP
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
                errors.append(f"_stack.back_cap must be a number in [{lo}, {hi}]")
            else:
                ok[k] = round(float(v), 2)
        elif k == "heading_hold":
            if v not in STACK_HEADING_HOLD:
                errors.append(f"_stack.heading_hold must be one of {list(STACK_HEADING_HOLD)}")
            else:
                ok[k] = v
        elif k == "kick":
            if v not in STACK_KICK:
                errors.append(f"_stack.kick must be one of {list(STACK_KICK)}")
            else:
                ok[k] = v
        else:
            errors.append(f"_stack.{k}: unknown (speed_cap, back_cap, heading_hold, kick)")
    return ok, errors


def stack_args(stack: dict) -> list[str]:
    """Validated stack dict -> fcctl options."""
    out = []
    if "speed_cap" in stack:
        out += ["--speed-cap", f"{stack['speed_cap']:.2f}"]
    if "back_cap" in stack:
        out += ["--back-cap", f"{stack['back_cap']:.2f}"]
    if "heading_hold" in stack:
        out += ["--heading-hold", stack["heading_hold"]]
    if "kick" in stack:
        out += ["--kick", stack["kick"]]
    return out


def load_robot_config(path: Path = CONFIG / "robots.json") -> tuple[list[RobotCfg], dict[str, str]]:
    """robots.json -> (RobotCfg list, {id: udp_host}). Keys core.RobotCfg does not declare are dropped, not an
    error (core.load_robots would raise on them); udp_host is "" when the entry has none."""
    raw = json.loads(path.read_text())
    names = {f.name for f in fields(RobotCfg)}
    robots = [RobotCfg(**{k: v for k, v in r.items() if k in names}) for r in raw]
    return robots, {str(r["id"]): str(r.get("udp_host") or "") for r in raw}


def default_robot_ids(source: str, robots: list[RobotCfg], udp_hosts: dict[str, str]) -> list[str]:
    """Robots controlled when --robots is not given: all in sim; on the camera source only those with an address
    (host or udp_host), since a hostless robot would join the match as a player that never moves. None has one:
    all (offline rehearsal)."""
    every = [r.id for r in robots]
    if source == "sim":
        return every
    return [r.id for r in robots if r.host or udp_hosts.get(r.id)] or every


def cam_url_for(url: str, host: str) -> str:
    """The POV feed runs on the robot, so cam_url's host is the robot's resolved control address (udp_host,
    --venue or --udp-host); robots.json only fixes the port and path."""
    if not url or not host:
        return url
    p = urllib.parse.urlsplit(url)
    return p._replace(netloc=host + (f":{p.port}" if p.port else "")).geturl()


def ssh_port_open(host: str, timeout: float = SSH_PROBE_S) -> bool:
    """Does host's sshd (port 22) accept a TCP connection within timeout? No login; aliases via ssh -G."""
    ip = resolve_host(host)
    if not ip:
        return False
    try:
        socket.create_connection((ip, 22), timeout).close()
        return True
    except OSError:
        return False


def pick_ssh_host(candidates: list[str], probe=ssh_port_open, wait_s: float = SSH_PROBE_S + 1.0) -> str:
    """The first candidate, in order, whose sshd answers. All are probed at once, so a dead first one (Tailscale
    down at a venue router without internet) costs about wait_s. None answers: the first (ssh reports why)."""
    if len(candidates) < 2:
        return candidates[0]
    res: dict[str, bool] = {}
    threads = [threading.Thread(target=lambda h=h: res.__setitem__(h, probe(h)), daemon=True) for h in candidates]
    for t in threads:
        t.start()
    deadline = time.monotonic() + wait_s
    for h, t in zip(candidates, threads):
        t.join(max(0.0, deadline - time.monotonic()))
        if res.get(h):
            return h
    return candidates[0]


BATTERY_LOW_PCT = 25   # Ready asks to swap the battery below this (last reading: on demand or App._battery_watch)
BATTERY_POLL_S = 90.0  # background fcctl battery per robot at most this often, idle only (App._battery_watch)
BATTERY_POLL_PHASES = ("off", "homed")   # ...and only in these phases: never with the walker up (ready, standing, busy)
BATTERY_WAIT_S = 6.0   # a walker-starting robot op waits at most this long for a background battery read on its robot
FIELD_SIZE_M = ((1.0, 10.0), (0.8, 8.0))   # field length / width limits (corner-tag centres), as _sync_field


def save_field_size(path: Path, length: float, width: float) -> None:
    """Set "length" / "width" in field.json, keeping every other key (goal mouth, ball, goal_edit) as it was."""
    data = json.loads(Path(path).read_text())
    data["length"], data["width"] = round(float(length), 3), round(float(width), 3)
    tmp = Path(path).with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    os.replace(tmp, path)


def battery_warning(b: dict | None, now: float) -> str:
    """'' or one line for the Ready question when the robot's last battery reading is low (wall power: no warning)."""
    if not b or not b.get("ok") or b.get("wall_power") or b.get("pct") is None or b["pct"] >= BATTERY_LOW_PCT:
        return ""
    return f"Battery {b['pct']} % ({max(0, now - b['t']) / 60:.0f} min ago): swap it before playing."


def warn_ready(card: dict, warn: str) -> dict:
    """Add a warning to the card's stand-up question (Ready / Re-arm / Get up; say it on the card as battery_warn)."""
    card["battery_warn"] = warn or None
    p = card.get("primary") or {}
    if warn and p.get("ask") and p.get("op") in ("robot.ready", "robot.getup") and not p["args"].get("home"):
        card["primary"] = {**p, "ask": warn + " " + p["ask"]}
    return card


def pov_feeds_allowed(source: str, video: str | None, camera: str, linked: bool) -> bool:
    """Onboard (robot POV) feeds only for real robots: the camera source on a live camera (not a recorded
    video or the synthetic renderer) with the link on. In sim or the test server a feed would be a stray
    HTTP client that nobody watches."""
    return source == "camera" and not video and camera != "synthetic" and linked


def variants(active: list[str]) -> list[list[str]]:
    """Who-plays variants (op match.players steps through them): every active robot, then each one alone."""
    return [list(active)] + ([[r] for r in active] if len(active) > 1 else [])


# ---------------------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------------------
def _xyyaw(o):
    """Pose-like thing (dataclass, dict, list) -> dict x/y[/yaw] or None."""
    if o is None:
        return None
    if hasattr(o, "pose"):
        o = o.pose
    if is_dataclass(o):
        o = asdict(o)
    if isinstance(o, dict):
        if "pose" in o and isinstance(o["pose"], dict):
            o = o["pose"]
        out = {k: float(o[k]) for k in ("x", "y", "yaw", "vx", "vy") if isinstance(o.get(k), (int, float))}
        return out if "x" in out else None
    if isinstance(o, (list, tuple)) and len(o) >= 2:
        return dict(zip(("x", "y", "yaw"), map(float, o[:3])))
    return None


def world_json(w: World | None, now: float) -> dict | None:
    """World -> the JSON shape of /state and the run log: ball and robots with `age` = now - capture time (s).
    None for no world."""
    if w is None:
        return None
    ball = None
    if w.ball is not None:
        ball = {"x": w.ball.x, "y": w.ball.y, "vx": w.ball.vx, "vy": w.ball.vy, "age": now - w.ball.t}
    robots = {rid: {"x": r.pose.x, "y": r.pose.y, "yaw": r.pose.yaw, "age": now - r.t} for rid, r in w.robots.items()}
    for rid, r in w.robots.items():   # eye board fix (tag blurred): say so, with the heading confidence
        if getattr(r, "src", "tag") not in ("tag", "sim"):
            robots[rid].update(src=r.src, yc=r.yaw_conf)
    return {"t": w.t, "ball": ball, "robots": robots}


def truth_json(tr) -> dict | None:
    """Sim.truth() (exact poses, for drawing) -> {ball, robots} as x/y[/yaw] dicts; None without one."""
    if not tr:
        return None
    robots = tr.get("robots", {}) if isinstance(tr, dict) else {}
    return {"ball": _xyyaw(tr.get("ball")), "robots": {k: _xyyaw(v) for k, v in robots.items()}}


def clean(o):
    """JSON-safe copy (brain debug may hold tuples, numpy numbers, dataclasses)."""
    if isinstance(o, float):
        return round(o, 4) if math.isfinite(o) else None
    if isinstance(o, (str, int, bool)) or o is None:
        return o
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, deque)):
        return [clean(v) for v in o]
    if is_dataclass(o):
        return clean(asdict(o))
    try:
        return clean(float(o))
    except (TypeError, ValueError):
        return str(o)


def validate_params(current: dict, changes: dict) -> tuple[dict, list[str]]:
    """Accepted subset of changes + list of errors. Only known keys; types and limits enforced."""
    ok, errors = {}, []
    for k, v in changes.items():
        if k not in current:
            errors.append(f"{k}: unknown parameter")
            continue
        old = current[k]
        if k in CHOICES:
            if v not in CHOICES[k]:
                errors.append(f"{k}: must be one of {CHOICES[k]}")
                continue
        elif isinstance(old, bool):
            if not isinstance(v, bool):
                errors.append(f"{k}: must be true/false")
                continue
        elif isinstance(old, (int, float)):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                errors.append(f"{k}: must be a number")
                continue
            lo, hi = LIMITS.get(k, (-1e9, 1e9))
            if not lo <= v <= hi:
                errors.append(f"{k}: {v} outside [{lo}, {hi}]")
                continue
            v = int(v) if isinstance(old, int) and float(v).is_integer() else float(v)
        elif isinstance(old, str):
            if not isinstance(v, str):
                errors.append(f"{k}: must be text")
                continue
        ok[k] = v
    return ok, errors


# ---------------------------------------------------------------------------------------
# pipeline analysis (pure functions: obs = [(t_capture, x, y, yaw)], sent = [(t, vx, vy, wz)])
# ---------------------------------------------------------------------------------------
def _mean(v):
    """Mean of a list; None when it is empty."""
    return sum(v) / len(v) if v else None


def _circmean(a):
    """Mean of angles (rad), safe across the +-pi wrap."""
    return math.atan2(sum(math.sin(x) for x in a), sum(math.cos(x) for x in a))


def _unwrap(yaws):
    """Yaws made continuous (no +-pi jumps), so they can be subtracted and averaged."""
    out = []
    for y in yaws:
        out.append(y if not out else out[-1] + wrap(y - out[-1]))
    return out


def _interp(t, ts, vs):
    """vs over the sorted times ts, linearly interpolated at t and held at the end values; 0.0 with no data."""
    if not ts:
        return 0.0
    if t <= ts[0]:
        return vs[0]
    if t >= ts[-1]:
        return vs[-1]
    i = bisect.bisect_right(ts, t)
    t0, t1 = ts[i - 1], ts[i]
    return vs[i - 1] + (vs[i] - vs[i - 1]) * (t - t0) / (t1 - t0) if t1 > t0 else vs[i]


def _cumulative(sent, rate):
    """Times and running integral of rate(cmd) for commands held from each send to the next."""
    ts, acc, out = [], 0.0, []
    for i, c in enumerate(sent):
        ts.append(c[0])
        out.append(acc)
        if i + 1 < len(sent):
            acc += rate(c) * (sent[i + 1][0] - c[0])
    return ts, out


def fit_lag(obs_t, obs_s, cmd_t, cmd_s, max_lag=1.0, step=0.01):
    """Delay tau and gain g that best fit obs_s(t) ~ g * cmd_s(t - tau) (least squares)."""
    best = None
    for k in range(int(max_lag / step) + 1):
        tau = k * step
        pred = [_interp(t - tau, cmd_t, cmd_s) for t in obs_t]
        pp = sum(p * p for p in pred)
        if pp < 1e-9:
            continue
        g = sum(p * o for p, o in zip(pred, obs_s)) / pp
        res = sum((o - g * p) ** 2 for p, o in zip(pred, obs_s))
        if best is None or res < best[0] - 1e-12:
            best = (res, tau, g)
    return None if best is None else (best[1], best[2])


def analyze_step(obs, sent, t_cmd0, t_cmd1, cmd):
    """Open-loop step: actual vs commanded travel, response delay, walk direction vs tag yaw."""
    out = {"cmd": [round(v, 3) for v in cmd], "obs": len(obs)}
    pre = [o for o in obs if o[0] < t_cmd0][-15:]
    if len(pre) < 2 or len(obs) - len(pre) < 5 or not sent:
        return {**out, "result": "no_data"}
    end = obs[-8:]
    x0, y0 = _mean([o[1] for o in pre]), _mean([o[2] for o in pre])
    x1, y1 = _mean([o[1] for o in end]), _mean([o[2] for o in end])
    un = _unwrap([o[3] for o in obs])
    n_pre = sum(1 for o in obs if o[0] < t_cmd0)
    yaw0 = _circmean([o[3] for o in pre])
    dyaw = _mean(un[-8:]) - _mean(un[max(0, n_pre - 15):n_pre])
    # commanded displacement: unicycle integration from the start heading
    cx = cy = th = 0.0
    for i, (t, vx, vy, wz) in enumerate(sent):
        dt = sent[i + 1][0] - t if i + 1 < len(sent) else 0.0
        c, s = math.cos(yaw0 + th), math.sin(yaw0 + th)
        cx, cy, th = cx + (c * vx - s * vy) * dt, cy + (s * vx + c * vy) * dt, th + wz * dt
    dx, dy = x1 - x0, y1 - y0
    dist, cmd_dist = math.hypot(dx, dy), math.hypot(cx, cy)
    out.update(start=[round(x0, 3), round(y0, 3), round(math.degrees(yaw0), 1)], end=[round(x1, 3), round(y1, 3)],
               cmd_dist_m=round(cmd_dist, 3), dist_m=round(dist, 3),
               cmd_yaw_deg=round(math.degrees(th), 1), yaw_deg=round(math.degrees(dyaw), 1))
    linear = cmd_dist > 0.03
    t_on = next((c[0] for c in sent if abs(c[1]) + abs(c[2]) + abs(c[3]) > 1e-6), t_cmd0)
    if linear:
        ux, uy = cx / cmd_dist, cy / cmd_dist
        during = [o[3] for o in obs if t_cmd0 <= o[0] <= t_cmd1 + 0.3] or [yaw0]
        expect = _circmean(during) + math.atan2(cmd[1], cmd[0])
        travel = math.atan2(dy, dx)
        out.update(gain_lin=round(dist / cmd_dist, 3),
                   heading_bias_deg=round(math.degrees(wrap(travel - expect)), 1) if dist > 0.05 else None,
                   lateral_m=round(ux * dy - uy * dx, 3),
                   yaw_drift_deg_per_m=round(math.degrees(dyaw) / dist, 1) if dist > 0.05 else None)
        sig = [(o[0], (o[1] - x0) * ux + (o[2] - y0) * uy) for o in obs if o[0] >= t_cmd0 - 0.3]
        rate = lambda c: math.hypot(c[1], c[2])  # noqa: E731
        thresh = 0.02
    else:
        sig = [(o[0], u - _mean(un[max(0, n_pre - 15):n_pre])) for o, u in zip(obs, un) if o[0] >= t_cmd0 - 0.3]
        sign = 1.0 if th >= 0 else -1.0
        sig = [(t, sign * s) for t, s in sig]
        rate = lambda c: sign * c[3]  # noqa: E731
        thresh = math.radians(4)
    if abs(th) > 0.15:
        out["gain_wz"] = round(dyaw / th, 3)
    ct, cs = _cumulative(sent, rate)
    fit = fit_lag([s[0] for s in sig], [s[1] for s in sig], ct, cs)
    out["latency_s"] = round(fit[0], 2) if fit else None
    onset = next((t for t, s in sig if t >= t_on and s > thresh), None)
    out["onset_s"] = round(onset - t_on, 2) if onset is not None else None
    moved = dist > 0.02 if linear else abs(dyaw) > math.radians(3)
    out["result"] = "done" if moved else "no_motion"
    bias = out.get("heading_bias_deg")
    out["pass"] = {"latency": out["latency_s"] is not None and out["latency_s"] < 0.35,
                   "bias": None if bias is None else abs(bias) < 5.0}
    return out


def _linfit(xs, ys):
    """Least-squares y = a + b x -> (a, b, residual sum of squares)."""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx > 1e-12 else 0.0
    a = my - b * mx
    return a, b, sum((y - a - b * x) ** 2 for x, y in zip(xs, ys))


def analyze_deadman(obs, t_mute, rest_speed=0.03, tail_s=0.3, lead_s=0.8):
    """Time from the last packet to the robot at rest, from overhead positions only.
    Progress along the walking direction is fitted as a + b*min(t, tau) (walk, then stand);
    the best tau over all frames is robust to centimetre-level camera noise."""
    out = {"obs": len(obs)}
    seg = [o for o in obs if t_mute is not None and o[0] >= t_mute - lead_s]
    before = [o for o in seg if o[0] <= t_mute]
    if t_mute is None or len(before) < 5 or len(seg) - len(before) < 5:
        return {**out, "result": "no_data"}
    _, vx, _ = _linfit([o[0] for o in before], [o[1] for o in before])
    _, vy, _ = _linfit([o[0] for o in before], [o[2] for o in before])
    v = math.hypot(vx, vy)
    out["speed_before"] = round(v, 3)
    if v < rest_speed:
        return {**out, "result": "never_moved", "stop_time_s": None, "pass": None}
    ux, uy = vx / v, vy / v
    ts = [o[0] for o in seg]
    ss = [(o[1] - seg[0][1]) * ux + (o[2] - seg[0][2]) * uy for o in seg]
    best = None
    for k in range(int((ts[-1] - t_mute) / 0.01) + 1):
        tau = t_mute + k * 0.01
        _a, b, res = _linfit([min(t, tau) for t in ts], ss)
        if best is None or res < best[0]:
            best = (res, tau, b)
    _res, tau, b = best
    out["coast_m"] = round(max(0.0, b) * (tau - t_mute), 3)
    if tau > ts[-1] - tail_s:
        return {**out, "result": "still_moving", "stop_time_s": None, "pass": False}
    st = round(tau - t_mute, 2)
    return {**out, "result": "stopped", "stop_time_s": st, "pass": st <= 0.5}


def ball_crossing(b, x_line: float, decel: float) -> tuple[float, float | None]:
    """(seconds, y) when ball b (x, y, vx, vy), rolling straight and slowing at `decel`, reaches
    x = x_line; (inf, None) if it rolls away or stops first. Same model as the brain's _arrival."""
    if abs(b.vx) < 1e-6 or (x_line - b.x) * b.vx <= 0:
        return math.inf, None
    sp = math.hypot(b.vx, b.vy)
    path = (x_line - b.x) / b.vx * sp
    a = max(1e-6, decel)
    disc = sp * sp - 2 * a * path
    if disc < 0:
        return math.inf, None
    return (sp - math.sqrt(disc)) / a, b.y + b.vy * (x_line - b.x) / b.vx


# /frame.jpg field overlay (goals.geometry, play frame) drawn with the composed "floor" homography; BGR kit colours
_BGR = {"blue": (255, 128, 47), "red": (61, 74, 255), "volt": (59, 212, 255), "chalk": (239, 246, 243), "ink": (0, 0, 0)}


def _dashes(pts, closed: bool, on: float = 0.07, off: float = 0.05):
    """Field-space dash segments along a polyline (metres)."""
    out, pts = [], list(pts) + ([pts[0]] if closed else [])
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        t = 0.0
        while t < d:
            t1 = min(d, t + on)
            out.append([(x0 + (x1 - x0) * t / d, y0 + (y1 - y0) * t / d), (x0 + (x1 - x0) * t1 / d, y0 + (y1 - y0) * t1 / d)])
            t = t1 + off
    return out


def draw_field_jpeg(jpg: bytes, ov: dict | None, goals: dict, quality: int = 75) -> bytes | None:
    """The field overlay on an annotated camera JPEG: fence (white, outlined), keep-in band (dashed volt), centre line /
    circle / spot, goal mouths (kit colour, both posts marked, labelled), kickoff spots. None = nothing drawn."""
    if not ov or not ov.get("floor") or not goals or not goals.get("geom"):
        return None
    import cv2
    import numpy as np
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return None
    hgt, wid = img.shape[:2]
    H, g = np.asarray(ov["floor"], dtype=np.float64), goals["geom"]
    th = max(2, round(wid / 400))

    def px(pts):
        """Field points (m) -> integer pixels: H maps onto 0..1 of the picture, scaled here by its size."""
        a = np.hstack([np.asarray(pts, dtype=np.float64).reshape(-1, 2), np.ones((len(pts), 1))]) @ H.T
        return np.round(a[:, :2] / a[:, 2:3] * [wid, hgt]).astype(np.int32)

    def line(pts, col, w, closed=False):
        """Polyline through field points, on a wider black line so it shows on any floor."""
        q = px(pts).reshape(-1, 1, 2)
        cv2.polylines(img, [q], closed, _BGR["ink"], w + 2 * th, cv2.LINE_AA)
        cv2.polylines(img, [q], closed, col, w, cv2.LINE_AA)

    def label(text, at, col, scale=0.6):
        """Text on a dark box centred at a field point, kept inside the picture."""
        x, y = (int(v) for v in px([at])[0])
        fs = scale * wid / 1280
        (tw, tht), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, fs, 2)
        x, y = max(4, min(wid - tw - 4, x - tw // 2)), max(tht + 4, min(hgt - 4, y + tht // 2))
        cv2.rectangle(img, (x - 4, y - tht - 4), (x + tw + 4, y + 6), (20, 15, 8), -1)
        cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, fs, col, 2, cv2.LINE_AA)

    shade = img.copy()
    for gl in g["goals"].values():
        cv2.fillPoly(shade, [px(gl["box"])], _BGR[gl["team"]], cv2.LINE_AA)
    img[:] = cv2.addWeighted(shade, 0.35, img, 0.65, 0)
    line(g["fence"], _BGR["chalk"], th + 1, closed=True)
    for a, b in _dashes(g["keepin"], True):
        cv2.line(img, *[tuple(int(v) for v in p) for p in px([a, b])], _BGR["volt"], th, cv2.LINE_AA)
    line(g["centre"], _BGR["chalk"], th)
    r = g["circle_r"]
    line([(r * math.cos(t / 24 * math.pi), r * math.sin(t / 24 * math.pi)) for t in range(48)], _BGR["chalk"], th, closed=True)
    cv2.circle(img, tuple(int(v) for v in px([(0.0, 0.0)])[0]), 2 * th, _BGR["chalk"], -1, cv2.LINE_AA)
    for name, gl in g["goals"].items():
        col = _BGR[gl["team"]]
        line(gl["posts"], col, 3 * th)
        for p in px(gl["posts"]):
            cv2.circle(img, (int(p[0]), int(p[1])), 3 * th, _BGR["chalk"], -1, cv2.LINE_AA)
            cv2.circle(img, (int(p[0]), int(p[1])), 3 * th, col, th, cv2.LINE_AA)
        bx = gl["box"]
        label(f"{gl['team'].upper()} GOAL ({name})", ((bx[1][0] + bx[2][0]) / 2, 0.0), col)
    for team, (x, y) in g["kickoff"].items():
        k = 0.06
        line([(x - k, y), (x + k, y)], _BGR[team], th)
        line([(x, y - k), (x, y + k)], _BGR[team], th)
    fl = g["fence"]
    label("FENCE (fit)", ((fl[0][0] + fl[1][0]) / 2, (fl[0][1] + fl[1][1]) / 2), _BGR["chalk"], 0.5)
    kp = g["keepin"]
    label(f"KEEP-IN {g['margin']:.2f} m", ((kp[2][0] + kp[3][0]) / 2, kp[2][1]), _BGR["volt"], 0.5)
    if goals.get("edit"):
        label(f"GOALS EDITED{'' if goals.get('saved') else ' (NOT SAVED)'}: {goals.get('words', '')}",
              ((fl[2][0] + fl[3][0]) / 2, (fl[2][1] + fl[3][1]) / 2), _BGR["volt"], 0.5)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes() if ok else None


class ShotCounter:
    """Shots on one team's goal from the overhead ball track (camera goalie test; the sim test
    counts its own scripted shots).

    A shot starts when the ball rolls toward our goal line at >= shot_vmin and the rolling model
    (ball_decel) has it cross the line inside the mouth (+ shot_mouth_margin) within
    shot_horizon_s. It ends as
      conceded  a goal against us while it is on (or within GRACE_S after it ended),
      saved     no longer on target (stopped, reversed or deflected) for shot_end_s and our robot
                came within reach of the ball (robot + ball radius + 0.12 m) during the shot,
      missed    the same without our robot near the ball (stopped short, wide),
      unclear   ball not seen for 1 s.
    Goals are judged from the track (the camera match referee, App._goal_events, uses goal_seen too): a goal is the
    ball IN the goal, entered through the mouth. In the goal = at least IN_FIXES fixes with the whole ball over our
    goal line (depth <= -max(ball_radius, IN_MIN_M)) and no further back than the net (goal_depth + BACK_M). Through
    the mouth = the crossing interpolated between the last fix in front of the line and the first fix behind it is
    inside the mouth (+ MOUTH_M). A tracking gap across the line is fine (the net and robots hide the ball) when
    it is <= LOST_S, or <= GAP_S and the ball was last seen <= NEAR_M in front of the line. A goal counts once: the
    watcher re-arms when the ball is back >= REARM_M in front of the line.
    Not goals: a ball resting on the line / against a post that creeps a few cm over in camera jitter (Nov 29), a ball
    that goes behind the line wide of the mouth, a ball that turns up in the goal after a long gap or from far away.
    Dec 1 match (20261202T014050Z, video-checked): the old crossing rule (needed the ball >= 0.15 m out within the last
    1.5 s at the crossing tick) missed a ball a robot pushed in at walking speed (0.149 m) that then lay 0.19 m deep
    in the net for 23 s, and counted (20261202T010443Z) a ball on the line 1.4 cm over. A chip whose fixes jump
    from in front of the mouth to beside the net counts (Nov 29). A goal with no shot seen first counts as a
    conceded shot. Known gap: a ball carried through the air into the goal looks like a goal."""
    GRACE_S = 1.5
    LOST_S = 1.0     # fixes closer than this are one continuous track
    GAP_S = 5.0      # longest tracking gap across the line that can still be a goal (ball hidden by the net / a robot)
    NEAR_M = 0.4     # ...when the ball was last seen this close in front of the line
    IN_MIN_M = 0.08  # in the goal: the whole ball over the line, at least this far (Nov 29: jitter crept 7 cm over)
    IN_FIXES = 2     # fixes in the goal before it counts (one stray fix is not a goal)
    BACK_M = 0.3     # in the goal: up to goal_depth + this behind the line (a chipped ball's fix lands deep)
    REARM_M = 0.3    # after a goal: the ball must come back this far in front of the line before the next one
    MOUTH_M = 0.1    # the camera puts a ball beside the posts ~5-8 cm wide (Nov 27: a corner goal crossed at |y| 0.68)

    def __init__(self, team: str, field, params: dict):
        self.team, self.f, self.p = team, field, params
        self.side = -1.0 if team == "blue" else 1.0    # blue keeps the west goal
        self.shot: dict | None = None
        self.log: list[dict] = []
        self.quiet_until = -math.inf
        self.last_t = -math.inf     # newest ball fix seen (capture time)
        self.front: tuple | None = None   # last fix in front of our goal line (t, depth, y)
        self.over: tuple | None = None    # first fix behind the line since then (t, depth, y)
        self.in_n = 0               # fixes in the goal since the ball went over
        self.armed = True           # False after a goal until the ball is back in play

    def counts(self) -> dict:
        """{conceded, saved, missed, unclear, shots} over the shots ended so far."""
        c = {k: sum(1 for s in self.log if s["result"] == k) for k in ("conceded", "saved", "missed", "unclear")}
        return {**c, "shots": len(self.log)}

    def on_target(self, b) -> tuple[bool, float, float | None]:
        """(shot?, seconds to our goal line, y there) for ball fix b under the rolling model. Not a shot: slower than
        shot_vmin, already past the line, arriving later than shot_horizon_s or outside the mouth + margin."""
        p, f = self.p, self.f
        sp = math.hypot(b.vx, b.vy)
        if sp < float(p.get("shot_vmin", 0.3)) or self.side * b.x >= f.length / 2:
            return False, math.inf, None   # slow, or already past the line (a ball carried out of the net)
        t, y = ball_crossing(b, self.side * f.length / 2, float(p.get("ball_decel", 0.45)))
        ok = (t <= float(p.get("shot_horizon_s", 4.0))
              and abs(y) <= f.goal_width / 2 + float(p.get("shot_mouth_margin", 0.1)))
        return ok, t, y

    def goal_seen(self, now: float, world) -> bool:
        """This tick's ball fix makes the ball in our goal, entered through the mouth (once per goal)."""
        b = world.ball if world else None
        if b is None or now - b.t > 0.3 or b.t <= self.last_t:
            return False   # no new fix (the world repeats a ball it has not seen again)
        self.last_t = b.t
        f = self.f
        depth = f.length / 2 - self.side * b.x
        if depth > 0.0:
            self.front, self.over, self.in_n = (b.t, depth, b.y), None, 0
            self.armed = self.armed or depth >= self.REARM_M
            return False
        if self.over is None:
            self.over = (b.t, depth, b.y)
        if not -(f.goal_depth + self.BACK_M) <= depth <= -max(f.ball_radius, self.IN_MIN_M):
            return False
        self.in_n += 1
        if not self.armed or self.in_n < self.IN_FIXES or not self._entered():
            return False
        self.armed = False
        return True

    def _entered(self) -> bool:
        """The ball went over the line through the mouth: no long gap, crossing inside the mouth (+ MOUTH_M)."""
        if self.front is None or self.over is None:
            return False   # first seen behind the line
        (t0, d0, y0), (t1, d1, y1) = self.front, self.over
        gap = t1 - t0
        if gap > self.GAP_S or (gap > self.LOST_S and d0 > self.NEAR_M):
            return False   # turned up in the goal after a long gap / from far away (carried, placed)
        y = y0 + d0 / (d0 - d1) * (y1 - y0)
        return abs(y) < self.f.goal_width / 2 + self.MOUTH_M

    def update(self, now: float, world, robot_id: str | None) -> list[dict]:
        """One tick. Returns the shots that ended this tick (each also kept in self.log)."""
        ended = []
        conceded = self.goal_seen(now, world)
        b = world.ball if world else None
        fresh = b is not None and now - b.t <= 0.3
        me = world.robots.get(robot_id) if (world and robot_id) else None
        s = self.shot
        if conceded:
            if s is not None:
                ended.append(self._end(s, now, "conceded"))
            else:
                last = self.log[-1] if self.log else None
                if last is not None and now - last["t1"] <= self.GRACE_S and last["result"] != "conceded":
                    last["result"], last["late"] = "conceded", True   # it rolled in after all
                    ended.append(last)
                else:
                    ended.append(self._end({"t0": now, "v": None, "y": None, "near": False, "off_t": None}, now,
                                           "conceded", unseen=True))
            self.quiet_until = now + 3.0   # the ball sits in the goal / is carried back
            return ended
        if now < self.quiet_until:
            return ended
        if s is None:
            if fresh:
                ok, t, y = self.on_target(b)
                if ok:
                    self.shot = {"t0": now, "v": round(math.hypot(b.vx, b.vy), 2), "y": round(y, 2),
                                 "eta_s": round(t, 2), "from": [round(b.x, 2), round(b.y, 2)], "near": False,
                                 "off_t": None, "seen_t": now}
            return ended
        if fresh:
            s["seen_t"] = now
            if me is not None and now - me.t <= 0.3:   # (the World keeps a lost robot's last fix for seconds)
                reach = self.f.robot_radius + self.f.ball_radius + 0.12
                s["near"] = s["near"] or math.hypot(me.pose.x - b.x, me.pose.y - b.y) <= reach
            ok = self.on_target(b)[0]
            s["off_t"] = None if ok else (s["off_t"] or now)
            if s["off_t"] is not None and now - s["off_t"] >= float(self.p.get("shot_end_s", 0.3)):
                ended.append(self._end(s, now, "saved" if s["near"] else "missed"))
        elif now - s["seen_t"] > self.LOST_S:
            ended.append(self._end(s, now, "unclear"))
        return ended

    def _end(self, s: dict, now: float, result: str, unseen: bool = False) -> dict:
        """Close shot s with `result`: its record goes into self.log and is returned. unseen: a goal with no shot
        seen first."""
        rec = {"t0": s["t0"], "t1": now, "result": result, "v": s.get("v"), "y": s.get("y"),
               "eta_s": s.get("eta_s"), "from": s.get("from"), "near": s.get("near", False)}
        if unseen:
            rec["unseen"] = True
        self.log.append(rec)
        self.shot = None
        return rec


# ---------------------------------------------------------------------------------------
# the app
# ---------------------------------------------------------------------------------------
class App:
    """The laptop app, one per process: the world source (Sim or Eye), the brains and Coach, the Link, the run in
    progress (test / match / warm-up) and everything the UI shows. start() runs tick() on the loop thread; HTTP
    threads call the public methods, which take self.lock themselves. A method whose docstring says "Caller holds
    the lock" must be called with it held. Threads, files and units: the notes at the top of this file."""

    def __init__(self, source: str = "sim", robot_ids: list[str] | None = None, video: str | None = None,
                 camera: str = "phone", dry_run_ops: bool = False, seed: int = 0, no_link: bool = False,
                 runs_root: Path = RUNS, presets_dir: Path = PRESETS, udp_hosts: dict[str, str] | None = None):
        """source "sim" or "camera"; robot_ids: the robots to control (None = default_robot_ids); video: a file,
        folder or "synthetic" instead of the live `camera`; no_link: camera source that sends nothing;
        dry_run_ops: robot ops go to a pretend robot instead of ssh; udp_hosts: --udp-host overrides.
        Builds everything and (camera source) starts the Eye; the loop starts in start(). An unknown robot id
        raises SystemExit."""
        self.source, self.dry_run_ops = source, dry_run_ops
        self.runs_root, self.presets_dir = runs_root, presets_dir
        self.field_path = CONFIG / "field.json"
        self.field = load_field(self.field_path)   # ONE live object: brains, referee, match flow, sim, eye, UI
        self.field_json = (self.field.length, self.field.width)
        self.field_source = "field.json"
        # Goal edits (goals.py): field.length is the PLAY frame's goal-to-goal length; fit_size is the camera fit
        # (or field.json); the camera's World is mapped into the play frame each tick. Camera only.
        self.fit_size = self.field_json
        self.goal_width_json = self.field.goal_width
        self.goal_edit = GOALS.load_edit(self.field_path) if source == "camera" else {}
        self.goal_saved = dict(self.goal_edit)
        self.pframe = GOALS.PlayFrame()
        self._apply_goals()
        self.ball_color_path = CONFIG / "ball_color.json"
        self.ball_profiles_path = CONFIG / "ball_profiles.json"   # purple / orange side by side (ballcal.py)
        self._ball_profiles: dict | None = None                    # loaded on first use (_balls)
        self._ball_notes = self._ball_radius_from_profile()        # before the Eye / sim read field.ball_radius
        self.all_robots, cfg_udp = load_robot_config()
        self.udp_hosts = {**cfg_udp, **(udp_hosts or {})}
        self.ssh_probe = ssh_port_open   # tests swap in a fake
        try:   # per robot: mDNS name (the ssh fallback when the robots.json host does not answer), Tailscale address
            self.venue_robots = json.loads((CONFIG / "venues.json").read_text())["robots"]
            self.mdns = {k: v.get("mdns", "") for k, v in self.venue_robots.items()}
        except (OSError, ValueError, KeyError, AttributeError, TypeError):
            self.venue_robots, self.mdns = {}, {}
        self.all_robots = [replace(r, cam_url=cam_url_for(r.cam_url, self.udp_hosts.get(r.id, ""))) for r in self.all_robots]
        ids = robot_ids or default_robot_ids(source, self.all_robots, self.udp_hosts)
        self.skipped = [] if robot_ids else [r.id for r in self.all_robots if r.id not in ids]
        unknown = set(ids) - {r.id for r in self.all_robots}
        if unknown:
            raise SystemExit(f"unknown robots {sorted(unknown)}; robots.json has {[r.id for r in self.all_robots]}")
        self.active = [r for r in self.all_robots if r.id in ids]
        self.cfg = {r.id: r for r in self.all_robots}
        self.impl_note = "brain+sim: real"
        # Every knob in one editable dict: fallbacks < brain defaults < sim defaults < params.json.
        sim_defaults = SIM_DEFAULTS if source == "sim" else {}
        self.params = {**PARAM_FALLBACKS, **BRAIN_DEFAULTS, **sim_defaults, **load_params()}
        self.base_params = dict(self.params)   # what "base" / preset loads start from
        self.preset_name: str | None = None
        self.preset_vals: dict = {}
        self.preset_profile: str | None = None
        self.preset_note = ""
        self.preset_stack: dict = {}            # "_stack": speed_cap / back_cap / heading_hold passed to fcctl ready/start
        self.brains = {r.id: Brain(r, self.field) for r in self.active}
        self.coach = Coach(self.brains, self.field)   # 1v1: one decision per tick for the playing robots
        self.tasks: dict[str, dict] = {}              # this tick's Coach tasks (per-robot params)
        self.sim = self.eye = self.link = None
        if source == "sim":
            self.sim = Sim(self.field, self.all_robots, self.params, seed=seed)
            self.sim.reset("kickoff")
        else:
            from .eye import Eye  # needs OpenCV (.venv-fc)
            # The camera sees the raw field.json rectangle (corner-tag centres: eye_fit_measured_field), never the
            # goal-edited play Field, whose length moves with a saved west_dx / east_dx.
            cam_field = replace(self.field, length=self.field_json[0], width=self.field_json[1],
                                goal_width=self.goal_width_json)
            self.eye = Eye(cam_field, self.all_robots, self.params, source=video or camera)
            self.eye.start()
            # Control-address candidates, best first (--udp-host, robots.json udp_host, mDNS, ssh host, Tailscale):
            # the link sends to the best one that answers and probes them all when none does.
            hosts = {r.id: candidate_hosts(r, (udp_hosts or {}).get(r.id, ""), cfg_udp.get(r.id, ""),
                                           self.venue_robots.get(r.id)) for r in self.active}
            self.link = None if no_link else Link(self.active, self.params, hosts=hosts)
            if self.link is not None:
                self.eye.gyro_source = self.link.gyro   # measured yaw rate from the acks: heading between tags
        self.lock = threading.RLock()   # guards everything below; re-entrant, so locked methods may call each other
        # The run in progress. mode: "idle", or the run's name: "play" (free play), a TESTS name, or "warmup".
        # test: that run's dict (name, robot, t0, run_dir + per-test keys; "flow": True = a Play-screen match driven
        # by self.flow), None while idle. _begin sets mode / test / run / metrics, _finish clears them.
        self.mode = "idle"
        self.test: dict | None = None
        self.run: RunLog | None = None
        self.metrics: Metrics | None = None
        self.last_summary: dict | None = None   # the last ended run's summary (also written to its summary.json)
        self.teleop: dict[str, tuple] = {}      # drive test: rid -> (vx, vy, wz as fractions of max_*, time set)
        self.events: deque = deque(maxlen=60)   # say(): {t, msg} lines for the UI
        # rid -> its latest robot op (robot_op): {op, cmd, running, rc, out, seq, t0, t_confirm, timeout_s, ...;
        # streamed ops add progress, t_end, cancelled}. Shown on the robot card and sent whole in /state.
        self.ops: dict[str, dict] = {}
        self._op_procs: dict[str, object] = {}   # rid -> Popen of its running streamed op (ready/getup/down): E-STOP kills it
        self._estop_ssh: dict[str, dict] = {}    # rid -> the fcctl estop over ssh in flight / last ({running, t, msg})
        self.robot_status: dict[str, dict] = {}   # rid -> its last fcctl status reply (_take_status)
        self.score = {"blue": 0, "red": 0}
        self.world: World | None = None
        self.cmds: dict[str, Cmd] = {}
        self.prev: dict[str, Cmd] = {}       # last command actually sent per robot (shaper memory)
        self.debug: dict[str, dict] = {}
        self.imu_bad: set[str] = set()      # bridge IMU level bad -> zero + end test (imu_bad)
        self.mux_lost: set[str] = set()     # bridge mux_ok false -> zero + end test (mux_lost)
        # E-stop latch per robot: {t, wall, by: operator|robot, confirmed, reason} (+ legs_off, ssh, ssh_sending,
        # ssh_due as evidence arrives). A latched robot gets a hard zero in every mode (halted). Cleared only by
        #   - a successful Home / Ready / Get up whose operator confirm came after the latch was set (_stream_body);
        #   - a latch the ROBOT set: also by an fcctl status that shows its stack off, or (idle only) the robot
        #     standing and not latched (_status_truth);
        #   - estop_clear in the sim.
        # Never by time, and never by acks: acks only set a latch or confirm one (_health_watch).
        self.estops: dict[str, dict] = {}
        self.estop_cleared: dict[str, float] = {}   # rid -> when its latch was cleared: an "estopped" ack from before
        #                                             that (+ 0.5 s) must not latch it again (_health_watch)
        self._watch_t: dict[str, float] = {}   # _status_watch: last background fcctl status per robot (monotonic)
        self._watch_busy: set[str] = set()     # ...and the robots whose background status is in flight
        self._fall_suspect: dict[str, float] = {}   # tilt held high / back down: check whether the legs went off
        self.rejoin: dict[str, float] = {}   # re-armed robot -> monotonic time its rejoin hold ends (halted until then)
        # No link (no ack within link.CONNECTED_AGE_S) = hard stop for that robot; brain + ramp reset on the drop
        # and again on the return, which holds zero LINK_BACK_HOLD_S. (Was: the brain kept ramping while the robot
        # sat at zero on its ttl, so the first packet after the return jumped to 0.45 m/s + 1.17 rad/s.)
        self.link_lost: set[str] = set()
        self.link_back: dict[str, float] = {}   # robot -> monotonic time its link-back hold ends
        self.link_lost_t: dict[str, float] = {}  # robot -> when its link dropped; gone once that drop paused the match
        self.tilt: dict[str, TiltThrottle] = {}   # ack IMU tilt held high -> zero translation (brain.TiltThrottle)
        self._lstat: dict[str, dict] = {}   # this tick's Link.status() ({} without a link)
        self._sim_ev_n = 0                  # sim.events already read by _goal_events
        # camera referee: one goal-line watcher per goal (ShotCounter.goal_seen), keyed by the team that defends it
        self._goal_refs = {t: ShotCounter(t, self.field, self.params) for t in ("blue", "red")}
        self._shots: ShotCounter | None = None    # camera goalie test: shots on the robot's goal
        self._paused = False                       # eye reported CAMERA PAUSED last tick
        self._ball_track: deque = deque(maxlen=2400)   # sim: ball sightings for /ball_track (the eye keeps its own)
        self._err_t: dict[str, float] = {}   # _throttled: when each message key was last said
        self._coach_errs: set[str] = set()   # Coach error kinds already logged
        self._seen_t: dict[str, float] = {}  # last sighting per robot (kickoff: stop waiting for an absent one)
        self._lk_t = 0.0                     # last time link / eye health went into the run log (2 Hz)
        self.loop_stats = {"hz": 0.0, "overruns": 0, "tick_ms": 0.0}
        self._dt = 1.0 / 30                  # this tick's period, s (1 / loop_hz)
        # Play screen: who plays (op match.players), the match flow, decision ticker, robot phases, feeds, video
        self.playing: list[str] = [r.id for r in self.active]
        self.flow: MatchFlow | None = None
        # coin toss for a free kick: seeded in the sim (repeatable runs), random on the floor
        self.flow_rng = random.Random(seed) if source == "sim" else random.Random()
        self.kick_want: dict[str, dict] = {}       # this tick's kick requests from the flow {rid: {id, side}}
        self._kick_live: dict[str, str] = {}       # kick id the app asked for last tick, per robot
        self._kick_abort: dict[str, dict] = {}     # kicks to abort {rid: {id, t}} (the flow stopped asking)
        self.last_match: dict | None = None
        self.auto: AutoPlay | None = None          # autoplay test: the solo demo loop (play.AutoPlay)
        self.auto_brain: Brain | None = None       # ...its own brain, whose team picks the attacked goal
        self.warm: Warmup | None = None            # show warm-up (play.Warmup), op show.warmup
        self.ticker = Ticker()
        self.robot_phase: dict[str, str] = {}    # rid -> last fcctl phase (off ... ready, fault: SPEC); absent = unknown
        self.battery: dict[str, dict] = {}       # last fcctl battery per robot: {ok, pct, volts, wall_power, error, t}
        self._batt_t: dict[str, float] = {}      # _battery_watch: last background read per robot (monotonic)
        self._batt_reading: dict[str, threading.Event] = {}   # _battery_watch: set when that robot's read ends
        self._dry_phase: dict[str, str] = {}     # --dry-run-ops: the pretend robots' fcctl phase
        self._op_seq = 0                            # robot op counter (ops[rid].seq)
        self.robot_phase_t: dict[str, float] = {}   # monotonic time each phase was reported (setup needs a fresh one)
        self.robot_phase_set_t: dict[str, float] = {}   # last phase change of any kind, resets to unknown included
        # Robot POV feeds: real robots only (camera source with a live camera and the link on), never sim/tests.
        real = pov_feeds_allowed(source, video, camera, self.link is not None)
        self.cams = {r.id: CamFeed(r.cam_url) for r in self.active
                     if real and r.cam_url and CAM_URL_RE.fullmatch(r.cam_url) and (r.host or self.udp_hosts.get(r.id))}
        self.recorder: Recorder | None = None
        self._finishing: threading.Thread | None = None   # the last run's summary writer (close() waits for it)
        self._stop = False                       # close() sets it: the loop thread ends
        self.say(f"started: source={source}, robots={[r.id for r in self.active]}"
                 + (f" ({', '.join(self.skipped)} not active: no host in robots.json; --robots to add)" if self.skipped else "")
                 + (", LINK OFF (nothing sent)" if source != "sim" and self.link is None else ""))
        self._ball_colors_from_profile()
        for note in self._ball_notes:
            self.say(note)

    # ---- small utilities -----------------------------------------------------
    def say(self, text: str, **extra) -> None:
        """One line for the UI's event list and, while a run is on, an event in its run log (extra: structured
        fields, logged only)."""
        self.events.append({"t": time.strftime("%H:%M:%S"), "msg": text})
        if self.run:
            self.run.event({"ev": text, **clean(extra)})

    def presets(self) -> list[str]:
        """Names of the saved presets (presets_dir/*.json)."""
        return sorted(p.stem for p in self.presets_dir.glob("*.json")) if self.presets_dir.exists() else []

    def preset_modified(self) -> list[str]:
        """Param keys whose live value is not base + the loaded preset (live edits since the load)."""
        want = {**self.base_params, **self.preset_vals}
        return sorted(k for k, v in self.params.items() if want.get(k) != v)

    # ---- loop ------------------------------------------------------------------
    def start(self) -> None:
        """Start the loop thread. Camera source: also one fcctl status per robot with a host (robot_op threads)."""
        threading.Thread(target=self._loop, daemon=True, name="fc-loop").start()
        if self.source == "camera":   # Play: one read-only fcctl status per robot, so each card shows a real next step
            for r in self.active:
                if r.host:
                    self.robot_op({"robot": r.id, "op": "status"})

    def _loop(self) -> None:
        """The loop thread: tick at loop_hz against absolute deadlines (a late tick counts as an overrun and the
        schedule restarts from now), then the background status / battery watchers. A tick that raises is survived:
        zero burst to every robot, the running test ends as loop_error, and the loop goes on."""
        nxt, last, period = time.monotonic(), time.monotonic(), None
        while not self._stop:
            dt = 1.0 / float(self.params.get("loop_hz", 30))
            t0 = time.monotonic()
            try:
                self.tick(dt)
            except Exception as e:  # noqa: BLE001 - the loop must survive; stop the robots and the test
                self._throttled("loop", f"loop error: {type(e).__name__}: {e}")
                if self.link:
                    self.link.stop_all()
                try:
                    with self.lock:
                        if self.test:
                            self._finish("loop_error", error=f"{type(e).__name__}: {e}")
                        self.mode = "idle"
                        self.prev.clear()
                except Exception as e2:  # noqa: BLE001
                    self._throttled("loop2", f"loop error while stopping: {type(e2).__name__}: {e2}")
            t1 = time.monotonic()
            self.loop_stats["tick_ms"] = round((t1 - t0) * 1000, 2)
            # average the interval, then invert: averaging 1/interval let one short catch-up interval after a late
            # tick (sleep to the absolute deadline) read as 170 Hz
            period = (t1 - last) if period is None else 0.9 * period + 0.1 * (t1 - last)
            self.loop_stats["hz"] = round(1.0 / max(period, 1e-6), 1)
            last = t1
            self._status_watch(t1)
            self._battery_watch(t1)
            nxt += dt
            if nxt < t1:
                self.loop_stats["overruns"] += 1
                nxt = t1
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _throttled(self, key: str, msg: str, every: float = 2.0) -> None:
        """say(msg) at most once per `every` seconds per key (messages the loop would repeat each tick)."""
        now = time.monotonic()
        if now - self._err_t.get(key, 0) > every:
            self._err_t[key] = now
            self.say(msg)

    def link_status(self) -> dict[str, dict]:
        """Link.status() per robot; {} without a link (sim, --no-link)."""
        return self.link.status() if self.link else {}

    def tick(self, dt: float) -> None:
        """One loop pass, all under the lock. The order matters:
        1. the world (sim or eye; camera frame -> play frame), with its time set to now; field size, camera pause;
        2. link status, then the watchers that can halt a robot: health / e-stop acks, e-stop over ssh, link loss;
        3. Coach tasks, then one command per active robot (_decide): a brain command as is, an emergency zero as is,
           any other app command through brain.shape; the tilt throttle on top; self.prev remembers what goes out;
        4. kick requests, metrics, and a halted robot may end the test (_health_end_test);
        5. out: Sim.step, or Link.send with the e-stop set and kicks (the deadman test's muted robot gets no packet);
        6. the run-log record, then _check_test (goals, test end, match flow), which shapes the NEXT tick's commands."""
        with self.lock:
            self._dt = dt
            now = time.monotonic()
            world = self.sim.observe(now) if self.sim else self.eye.latest()
            if self.eye is not None and not self.pframe.identity:
                world = self.pframe.world(world)   # camera frame -> play frame (edited goals)
            if world is not None and world.t != now:
                world = replace(world, t=now)   # brain measures observation age against "now"
            self.world = world
            if self.eye is not None:
                self._sync_field()
                self._watch_eye()
            elif world is not None and world.ball is not None and (
                    not self._ball_track or world.ball.t > self._ball_track[-1][0] + 1e-6):
                b = world.ball
                self._ball_track.append((b.t, b.x, b.y))
            lstat = self._lstat = self.link_status()
            self._health_watch(lstat)
            self._estop_escalate(now)
            self._link_watch(lstat, now)
            cmds, debug = {}, {}
            self.tasks = self._coach_tasks(world)
            self.kick_want = {}
            for r in self.active:
                want, dbg, src = self._decide(r, world, now)
                if src == "brain":
                    cmd = want
                elif src == "hard":   # emergency (_decide): zero at once
                    cmd = Cmd.stop(want.tag)
                else:   # every app-made command, ordinary stops included, gets the brain's clamp + rate limit
                    cmd = shape(want, self.prev.get(r.id, Cmd()), dt, self._with_back_cap(r.id, self.params))
                thr = self._tilt_throttle(r.id, lstat, now)
                if thr.active and (cmd.vx or cmd.vy):
                    cmd, src = thr.apply(cmd), "tilt"
                if src != "brain" and self.mode in BRAIN_MODES and r.id in self.brains:
                    self._brain(r.id).sent(cmd)   # next brain ramp starts from what really went out
                self.prev[r.id] = cmd
                cmds[r.id], debug[r.id] = cmd, dbg
            kicks = self._kick_tick(now)
            if self.eye is not None and cmds:
                self.eye.note_cmds(now, cmds)   # heading between decoded tags (eye board tracking)
            acks = self.link.drain_acks() if (self.link and self.run) else []
            if self.metrics:
                self.metrics.tick(now, world, {k: (c.vx, c.vy, c.wz, c.tag) for k, c in cmds.items()},
                                  self.params["stale_stop_s"], lstat, acks)
            self._health_end_test()
            t = self.test
            muted = {t["robot"]} if t and t["name"] == "deadman" and t.get("phase") == "mute" else set()
            if self.sim:
                out = {r.id: cmds.get(r.id, Cmd.stop()) for r in self.all_robots}
                for rid in muted:   # emulate the bridge: last packet held for ttl_s, then zero
                    held = now - t.get("last_sent_t", now) < float(self.params.get("ttl_s", 0.25))
                    out[rid] = t.get("last_sent", Cmd()) if held else Cmd.stop("ttl")
                self.sim.step(out, dt)
            elif self.link:
                self.link.send({k: v for k, v in cmds.items() if k not in muted}, estop=self._estop_pending(now),
                               **({"kicks": kicks} if kicks else {}))
            if t and t["name"] in ("step", "deadman") and t["robot"] not in muted:
                c = cmds[t["robot"]]
                t["sent"].append((now, c.vx, c.vy, c.wz))
                t["last_sent_t"], t["last_sent"] = now, c
            self.cmds, self.debug = cmds, debug
            said = self.ticker.update(now, debug, self.cfg, self.playing) if self.mode in ("play", "match") else []
            if self.run:
                rec = {"w": world_json(world, now),
                       "c": {k: [c.vx, c.vy, c.wz, c.tag] for k, c in cmds.items()},
                       "d": clean(debug)}
                if muted:
                    rec["mute"] = sorted(muted)
                if self.sim:
                    rec["tr"] = truth_json(self.sim.truth())
                if acks:
                    rec["a"] = acks
                if said:
                    rec["tk"] = [x["text"] for x in said]
                if self.flow:
                    rec["m"] = {"phase": self.flow.phase, "score": self.flow.score, "clock": round(self.flow.clock, 2),
                                "touches": self.flow.touches}
                if now - self._lk_t >= 0.5:   # link/IMU/eye health at 2 Hz
                    self._lk_t = now
                    if lstat:
                        rec["lk"] = {rid: {k: st.get(k) for k in (
                            "imu", "hold", "imu_hold", "mux_ok", "auth", "connected", "ack_age", "rtt_ms", "rtt_p95_ms", "loss",
                            "profile", "bridge_ok", "bridge", "extra", "sent", "acks", "addr")} for rid, st in lstat.items()}
                    if self.eye:
                        es = self.eye.status()
                        rec["eye"] = {"fps": es["fps"], "calibrated": es["calibrated"], "msg": es["message"][:80],
                                      "cal": (es.get("cal") or {}).get("state"),
                                      "paused": es.get("paused"), "picture_age": es.get("picture_age")}
                self.run.event(rec)
            self._check_test(world, now)

    # ---- watchers: run every tick before the commands; each can halt a robot ----------------------------
    def _health_watch(self, lstat: dict) -> None:
        """Robot health from the bridge acks: IMU level bad, or the mux no longer forwarding."""
        bad = {rid for rid, st in lstat.items() if ((st or {}).get("imu") or {}).get("level") == "bad"}
        for rid in sorted(bad - self.imu_bad):
            imu = lstat[rid].get("imu")
            self.say(f"IMU BAD on {rid}: sending zero ({', '.join((imu or {}).get('reasons') or []) or 'level bad'})"
                     " - zero speed does not fix a false tilt: E-STOP (Esc) if it misbehaves", robot=rid, imu=imu)
        for rid in sorted(self.imu_bad - bad):
            self.say(f"IMU on {rid} no longer bad", robot=rid, imu=lstat.get(rid, {}).get("imu"))
        self.imu_bad = bad
        lost = {rid for rid, st in lstat.items() if (st or {}).get("mux_ok") is False}
        for rid in sorted(lost - self.mux_lost):
            self.say(f"MUX LOST on {rid} (bridge hold: {lstat[rid].get('hold')}): sending zero. The walker keeps its"
                     " last command without the mux - E-STOP (Esc) if it is still walking", robot=rid, hold=lstat[rid].get("hold"))
        for rid in sorted(self.mux_lost - lost):
            self.say(f"mux on {rid} ok again", robot=rid)
        self.mux_lost = lost
        now = time.monotonic()
        for rid, st in lstat.items():   # SPEC v1.1: acks carry "estopped"
            if (st or {}).get("estopped") is not True or st.get("ack_age") is None:
                continue
            ack_t, e = now - st["ack_age"], self.estops.get(rid)
            if e is not None:
                # "estopped" says the latch is set; "legs_off" (newer bridges) says the controller manager confirmed
                # no leg controller is active. "legs off" is said only on that evidence.
                lo = (st.get("extra") or {}).get("legs_off")
                if not e["confirmed"] and ack_t >= e["t"]:
                    e["confirmed"], e["legs_off"] = True, lo
                    self.say(f"E-STOP confirmed by {rid}: " + ("legs off (controller manager), latched until Ready"
                             if lo is True else "latched; legs off NOT confirmed yet (bridge retrying)" if lo is False
                             else "latched until Ready (legs off not reported by this bridge)"), robot=rid)
                elif e.get("legs_off") is False and lo is True and ack_t >= e["t"]:
                    e["legs_off"] = True
                    self.say(f"E-STOP on {rid}: legs off confirmed (controller manager)", robot=rid)
            elif ack_t > self.estop_cleared.get(rid, -math.inf) + 0.5:
                extra = st.get("extra") or {}
                bridge = st.get("bridge") if isinstance(st.get("bridge"), dict) else {}
                reason = str(extra.get("estop_reason") or bridge.get("estop_reason") or "robot reports estopped")[:80]
                self._latch(rid, "robot", confirmed=True, reason=reason)

    def _link_watch(self, lstat: dict, now: float) -> None:
        """Link on: a robot without a recent ack is "no link" (hard zero). On the drop and on the return its brain
        and ramp restart from zero; the return holds zero LINK_BACK_HOLD_S. Shorter gaps: once the robot's bridge
        must be publishing zero (link status "zeroed": no ack for longer than the packet ttl, or a bridge hold), the
        ramp memory follows it to zero, so the next command ramps up from standstill instead of stepping back to the
        old speed (bridge ttl 0.25 s < CONNECTED_AGE_S 1 s). Healthy links: no effect."""
        if self.link is None:
            if self.link_lost or self.link_back:
                self.link_lost.clear()
                self.link_back.clear()
                self.link_lost_t.clear()
            return
        for r in self.active:
            st = lstat.get(r.id) or {}
            if st.get("zeroed"):
                was = self.prev.get(r.id)
                hold = st.get("hold")
                if st.get("connected") and was is not None and (abs(was.vx) > 0.02 or abs(was.vy) > 0.02 or abs(was.wz) > 0.05):
                    # an ack-only gap (or a bridge hold) while it walked: visible, once per 10 s per robot
                    age = st.get("ack_age")
                    self._throttled(f"zeroed:{r.id}", f"{r.id.upper()}: " + (f"bridge hold {hold}: ramp restarted from zero"
                                    if hold else f"no acks {age:.1f} s (Wi-Fi stall)" if age is not None
                                    else "no acks (Wi-Fi stall)"), every=10.0)
                # Only a bridge hold (it refuses motion until released) restarts the ramp. An ack-only gap does not:
                # Dec 1 night the Mac's Wi-Fi stalled ~0.4 s every 0.53 s, and restarting on each gap held every
                # command to one accel step (carry 0.60 -> 0.26 m/s, kickoff 0.35 -> 0.13; run 20261202T060045Z).
                if hold:
                    self._restart_from_zero(r.id, "robot_zero", forget=False)
            up = bool(st.get("connected"))
            if not up and r.id not in self.link_lost:
                self.link_lost.add(r.id)
                self.link_back.pop(r.id, None)
                self.link_lost_t[r.id] = now
                self._restart_from_zero(r.id, "no_link")
                if self.mode != "idle":
                    self.say(f"NO LINK to {r.id}: sending zero, brain and ramp reset", robot=r.id)
            elif not up and now - self.link_lost_t.get(r.id, math.inf) >= LINK_PAUSE_S:
                # a playing robot without its link for LINK_PAUSE_S pauses the match like a fall (the clock ran to
                # full time with both links lost: run 20261202T114551Z), once per drop: Resume goes on without it
                # if the operator wants.
                if self.flow is not None and r.id in self.flow.cfg and self.flow.phase in ("countdown", "play"):
                    del self.link_lost_t[r.id]
                    self._pause_match(f"{r.id.upper()} NO LINK")
            elif up and r.id in self.link_lost:
                self.link_lost.discard(r.id)
                self.link_lost_t.pop(r.id, None)
                self._restart_from_zero(r.id, "link_back")
                self.link_back[r.id] = now + LINK_BACK_HOLD_S
                if self.mode != "idle":
                    self.say(f"link to {r.id} back: zero for {LINK_BACK_HOLD_S:.1f} s, then ramps from zero", robot=r.id)

    def _link_gate(self, rid: str, now: float) -> str | None:
        """"no_link" / "link_back" (hold after the return) while that robot must get zero, else None."""
        if rid in self.link_lost:
            return "no_link"
        t = self.link_back.get(rid)
        if t is not None:
            if now < t:
                return "link_back"
            self.link_back.pop(rid, None)
        return None

    def _restart_from_zero(self, rid: str, tag: str, forget: bool = True) -> None:
        """rid is at zero: the app's ramp memory and every brain that may drive it start from zero (forget: the
        brains also drop their plan and pose history, for a link drop / return)."""
        self.prev[rid] = Cmd.stop(tag)
        brains = [self.brains.get(rid)]
        if self.auto_brain is not None and rid == (self.test or {}).get("robot"):
            brains.append(self.auto_brain)
        for b in filter(None, brains):
            if forget:
                b.reset()
                b.out = Cmd.stop(tag)
            else:
                b.sent(Cmd.stop(tag))   # (also marks the last command as not executed, for its pose prediction)

    def _hard_stop(self, tag: str, rids: list[str] | None = None) -> None:
        """EMERGENCY zero (_decide): a zero burst now and the ramp memory of these robots (default every active one)
        at zero, so nothing coasts down a ramp and what follows ramps up from standstill. Caller holds the lock."""
        if self.link:
            self.link.stop_all()
        for rid in rids if rids is not None else [r.id for r in self.active]:
            self._restart_from_zero(rid, tag, forget=False)

    def _latch(self, rid: str, by: str, confirmed: bool, reason: str = "", t: float | None = None) -> None:
        """E-stop latch for one robot. Caller holds the lock (or is the loop)."""
        if rid in self.estops:
            return
        self.estops[rid] = {"t": time.monotonic() if t is None else t, "wall": time.strftime("%H:%M:%S"), "by": by,
                            "confirmed": confirmed, "reason": reason}
        self.say(f"E-STOP {rid} ({by}{': ' + reason if reason else ''}): zero commands until Get up / Ready re-arms it",
                 robot=rid, estop=self.estops[rid])
        # A player down (fall, Mark fallen, robot latch, E-STOP) pauses the match: Get up, then P. It is an emergency:
        # every robot stops HARD, not ramped. The paused flow's zero bypasses the brain's guards, and a fallen robot
        # whose tag is lost > opp_keep_s is no obstacle any more, so a ramped coast (~0.27 m) could walk into it.
        if self.flow is not None and rid in self.flow.cfg and self._pause_match(f"{rid.upper()} DOWN"):
            self._hard_stop("down")

    def _tilt_throttle(self, rid: str, lstat: dict, now: float) -> TiltThrottle:
        """The robot's tilt throttle, updated with its newest ack (sim: no acks, never active)."""
        thr = self.tilt.get(rid)
        if thr is None:
            thr = self.tilt[rid] = TiltThrottle()
        st = lstat.get(rid) or {}
        was = thr.active
        thr.update(now, (st.get("imu") or {}).get("tilt_deg"), st.get("ack_age"))
        if thr.active != was:
            self._fall_suspect[rid] = now   # it tipped (or flopped back down): fcctl status says whether its legs are off
            self.say(f"TILT on {rid}: IMU {thr.tilt:.0f} deg held: zero translation until it is upright" if thr.active
                     else f"tilt on {rid} back to {thr.tilt:.0f} deg: commands pass again", robot=rid, tilt=thr.tilt)
        return thr

    def halted(self, rid: str) -> str | None:
        """Why this robot gets a hard zero in every mode, or None: "estopped" (latch), "imu_bad", "mux_lost", or
        "rejoining" (the hold after a re-arm, which expires here)."""
        if rid in self.estops:
            return "estopped"
        if rid in self.imu_bad:
            return "imu_bad"
        if rid in self.mux_lost:
            return "mux_lost"
        t = self.rejoin.get(rid)
        if t is not None:
            if time.monotonic() < t:
                return "rejoining"
            self.rejoin.pop(rid, None)
        return None

    def _estop_pending(self, now: float) -> set[str]:
        """Robots that get an e-stop packet this tick: operator presses not yet confirmed by an ack, for
        ESTOP_RESEND_S after the press, and, for a press made after the operator confirmed a Ready / Get up, for as
        long as that op restarts the robot's bridge. An older unconfirmed press is what that op re-arms (_stream_body
        clears it by the same t_confirm rule): resent, it would latch the new bridge and drop the robot again."""
        return {rid for rid, e in self.estops.items() if not e["confirmed"] and e["by"] == "operator"
                and (now - e["t"] < ESTOP_RESEND_S or (self._rearming(rid, now)
                                                     and e["t"] >= self.ops[rid].get("t_confirm", -math.inf)))}

    def _rearming(self, rid: str, now: float) -> bool:
        """A Ready / Get up for rid is running or ended < ESTOP_RESEND_S ago: its bridge is restarted on the way, so
        an operator e-stop pressed meanwhile is resent until that new bridge confirms it."""
        op = self.ops.get(rid) or {}
        return op.get("op") in REARM_OPS and (bool(op.get("running")) or now - op.get("t_end", -math.inf) < ESTOP_RESEND_S)

    HALT_WORDS = {"estopped": "is e-stopped (Get up / Ready re-arms it)", "imu_bad": "has a bad IMU",
                  "mux_lost": "lost its mux", "rejoining": "is rejoining (2 s)"}

    def halt_reason(self, ids: list[str]) -> str:
        """Why a kickoff / warm-up is refused while these playing robots are halted, and the way out. Caller holds
        the lock. (Was "red halted by the bridge" for every case, also for an operator e-stop.)"""
        why = "; ".join(f"{rid} {self.HALT_WORDS.get(self.halted(rid) or '', self.halted(rid) or 'is halted')}"
                        for rid in ids)
        return f"{why}, or play without {'it' if len(ids) == 1 else 'them'} (Who plays)"

    def robot_card(self, rid: str, now: float | None = None) -> dict:
        """play.robot_state for one robot from what the app knows (the pretend robot of --dry-run-ops without a link
        counts as linked). Caller holds the lock."""
        now = time.monotonic() if now is None else now
        pretend = self.dry_run_ops and self.link is None and self.sim is None
        linked = pretend or (self.link is not None and bool((self._lstat.get(rid) or {}).get("connected")))
        return robot_state(self.source, self.cfg[rid].host, self.dry_run_ops, self.robot_phase.get(rid),
                           self.phase_age(rid, now), self.ops.get(rid), self.estops.get(rid), linked,
                           str((self.robot_status.get(rid) or {}).get("detail") or ""), rid, now)

    def not_ready(self, rid: str) -> str | None:
        """Why a match / Play mode must not start with this real robot (None = go): its card state must be READY
        (phase ready + bridge acks + no latch). The ONE ready predicate: mode tiles, K, P and the ready pips. The sim
        is always ready. Caller holds the lock."""
        if self.sim is not None:
            return None
        st = self.robot_card(rid)
        if st["state"] == "READY":
            return None
        n, act = rid.upper(), (st["primary"] or {}).get("label")
        if st["state"] == "DOWN":
            return f"{n} down: {act} on its card"
        return f"{n} not ready ({st['state'].lower()}): " + (f"{act} on its card" if act else st["label"] or "wait")

    def out_of_play(self, rid: str) -> str | None:
        """halted(), or "no_link": the link is on and the robot's bridge has not acked within
        link.CONNECTED_AGE_S (it cannot move on our commands). For the Coach and the kickoff wait."""
        h = self.halted(rid)
        if h:
            return h
        if self.link is not None and not (self._lstat.get(rid) or {}).get("connected"):
            return "no_link"
        return None

    def _health_end_test(self) -> None:
        """A latched, IMU-bad or mux-lost robot that the running test involves ends the test with that result. Not a
        Play-screen match (a latch pauses it: _latch; otherwise that robot just holds zero) and not sim_eval."""
        t = self.test
        if not t or t["name"] == "sim_eval" or t.get("flow") or not (self.imu_bad or self.mux_lost or self.estops):
            return
        involved = {t["robot"]} if t.get("robot") else {r.id for r in self.active}
        for result, ids, key in (("estopped", set(self.estops), "estop"), ("imu_bad", self.imu_bad, "imu"),
                                 ("mux_lost", self.mux_lost, "hold")):
            if key == "estop":
                hit = sorted(involved & ids)
                if hit:
                    self._finish(result, estop={rid: self.estops[rid] for rid in hit})
                    return
                continue
            hit = sorted(involved & ids)
            if hit:
                self._finish(result, **{key: {rid: self._lstat.get(rid, {}).get(key) for rid in hit}})
                return

    # ---- one robot's command -------------------------------------------------------------------------
    def _decide(self, r: RobotCfg, world: World | None, now: float) -> tuple[Cmd, dict, str]:
        """(want, debug, src): src "brain" = already shaped by the brain, "hard" = immediate zero, "app" = app-made
        command that goes through brain.shape.
        Stops come in two kinds, decided here and nowhere else:
        - EMERGENCY, zero at once ("hard"): the robot is halted (E-STOP, IMU bad, mux lost, rejoining) or out of
          reach (no link, link-back hold). The operator's STOP (Space) and E-STOP press also reset the ramp memory
          (App.stop / App.estop), and so does a link drop or a bridge that zeroed on its own (_link_watch), so what
          follows starts from zero. The same burst + reset (App._hard_stop) for every robot when a player DOWN pauses
          a match (App._latch), for a mode switch that ends a run, and for a step / deadman robot past the field
          edge. The tilt throttle (zero translation at once) is the one other instant cut.
        - ORDINARY, everything else (full time / test end -> idle, countdown, goal, restart, pause (P), benched,
          warm-up / autoplay holds, camera stale, brain error, teleop release, brain stops): an "app" zero that
          brain.shape ramps down at decel_vx / decel_wz like any speed change (Nov 30: speed steps tipped robots)."""
        mode, test = self.mode, self.test or {}
        idle = (Cmd.stop("idle"), {"role": "idle", "phase": mode, "target": None}, "app")
        halt = self.halted(r.id)
        if halt:   # first, in every mode (an IMU fault while an ended run ramps down still cuts at once)
            return Cmd.stop(halt), {"role": "idle", "phase": halt, "target": None}, "hard"
        if mode in ("idle", "sim_eval"):
            return idle
        if mode in ONE_ROBOT_TESTS and r.id != test.get("robot"):
            return idle
        gate = self._link_gate(r.id, now)
        if gate:
            if mode == "deadman":   # its mute phase drops the acks on purpose: keep the pipeline's own phases
                me = world.robots.get(r.id) if world else None
                res = self._pipeline_cmd(test, me is not None and now - me.t <= self.params["stale_stop_s"], now)
                if test.get("phase") == "mute":
                    return res
            elif mode == "step":
                self._pipeline_cmd(test, True, now)   # phase bookkeeping only; the stop below is what goes out
            return Cmd.stop(gate), {"role": "idle", "phase": gate, "target": None}, "hard"
        if mode in ("play", "match") and r.id not in self.playing:
            return Cmd.stop("benched"), {"role": "idle", "phase": "benched", "target": None}, "app"
        flow_goto = flow_role = flow_app = None
        if mode == "match" and test.get("flow") and self.flow:
            kind, arg = self.flow.command(r.id)
            if kind == "stop":
                return Cmd.stop(arg), {"role": "idle", "phase": arg, "target": None}, "app"
            if kind == "kick":    # the robot's kick controller moves it: zero at once, never the brain
                self.kick_want[r.id] = {k: arg[k] for k in ("id", "side", "fire") if k in arg}   # fire: armed or fire
                return Cmd.stop("kick"), {"role": "kick", "phase": "kick", "target": None}, "hard"
            if kind == "app":
                flow_app = arg
            else:
                flow_goto, flow_role = (arg, None) if kind == "goto" else (None, arg)
        if mode == "warmup":
            if not self.warm or r.id not in self.warm.cfg:
                return idle
            kind, arg = self.warm.want.get(r.id, ("stop", "warmup"))
            if kind == "stop":
                return Cmd.stop(arg), {"role": "warmup", "phase": arg, "target": None}, "app"
            flow_goto, flow_app = (arg, None) if kind == "goto" else (None, arg)
        if mode == "drive":
            vx, vy, wz, t = self.teleop.get(r.id, (0, 0, 0, 0))
            if now - t > self.params["teleop_timeout_s"]:
                return Cmd.stop("teleop:timeout"), {"role": "drive", "phase": "keys idle", "target": None}, "app"
            p = self.params
            return (Cmd(vx * p["max_vx"], vy * p["max_vy"], wz * p["max_wz"], "teleop"),
                    {"role": "drive", "phase": "keys", "target": None}, "app")
        me = world.robots.get(r.id) if world else None
        fresh = me is not None and now - me.t <= self.params["stale_stop_s"]
        if mode in ("step", "deadman"):
            return self._pipeline_cmd(test, fresh, now)
        if not fresh:
            return Cmd.stop("stale"), {"role": "idle", "phase": "not seen", "target": None}, "app"
        if flow_app is not None:     # show moves: celebration turn, warm-up moves (smoothed by brain.shape)
            return flow_app, {"role": "show", "phase": flow_app.tag, "target": None}, "app"
        params = self.params
        if mode == "autoplay" and self.auto:
            kind, arg = self.auto.want
            if kind == "stop":
                return Cmd.stop(arg), {"role": "idle", "phase": arg, "target": None}, "app"
            if kind == "app":
                return arg, {"role": "autoplay", "phase": "backoff", "target": None}, "app"
            if kind == "goto":
                x, y, yaw, vmax = arg
                params = {**params, "role_mode": "goto", "goto_x": x, "goto_y": y, "goto_yaw": yaw,
                          "max_vx": min(params["max_vx"], vmax), "goto_tol_m": 0.05}
            else:
                params = {**params, "role_mode": "attack"}
        elif mode == "goto" or flow_goto:
            tgt = flow_goto or test["target"]
            params = {**params, "role_mode": "goto", "goto_x": tgt[0], "goto_y": tgt[1],
                      "goto_yaw": tgt[2] if len(tgt) > 2 else None}
            if len(tgt) > 3 and tgt[3] is not None:     # show walks: a calmer speed cap
                params["max_vx"] = min(params["max_vx"], tgt[3])
        elif flow_role:
            params = {**params, "role_mode": flow_role}
            f = self.flow
            if f is not None and f.phase == "free_kick" and f.fk and r.id == f.fk["grid"] \
                    and f.fk["stage"] in ("kick", "result"):    # it walks into goal and settles at normal speed
                # the free-kick goalie (show): on a line near the goal, slow and late, so it moves toward the shot
                # but a shot aimed past its reach goes in (params free_kick_keeper_*)
                params.update(goalie_dist=params["free_kick_keeper_dist_m"],
                              goalie_vmax=params["free_kick_keeper_vmax"], gk_lag_s=params["free_kick_keeper_lag_s"])
        elif mode == "push_ball":
            params = {**params, "role_mode": "attack"}
        elif mode == "goalie":
            params = {**params, "role_mode": "defend"}
        elif mode == "match":
            params = {**params, "role_mode": "auto"}
        if params.get("role_mode") == "auto" and r.id in self.tasks:   # 1v1: the Coach's task for this robot
            params = {**params, **self.tasks[r.id]}
        params = self._with_back_cap(r.id, params)
        try:
            cmd, dbg = self._brain(r.id).decide(world, params)
        except Exception as e:  # noqa: BLE001 - a brain bug must not move the robot
            self._throttled(f"brain-{r.id}", f"brain error {r.id}: {type(e).__name__}: {e}")
            return Cmd.stop("brain_error"), {"role": "idle", "phase": "brain error", "target": None}, "app"
        dbg = clean(dbg or {})
        if mode == "goto":
            test["done_since"] = (test.get("done_since") or now) if dbg.get("done") else None
        return cmd, dbg, "brain"

    def _coach_tasks(self, world: World | None) -> dict[str, dict]:
        """Play / match: the Coach over the playing robots. It assigns tasks only while every playing robot is in
        auto (a forced attack / defend job means no Coach), both are tracked and the ball is seen ({} otherwise:
        each brain plays alone, vs a human). A Coach error is logged once per kind and gives {}: the match goes on."""
        if world is None or self.mode not in ("play", "match"):
            return {}
        flow = self.flow if self.mode == "match" and (self.test or {}).get("flow") else None
        play_job = self.params.get("role_mode") if self.mode == "play" else "auto"   # (a match runs auto)
        if any((flow.roles.get(k, "auto") if flow else play_job) != "auto" for k in self.playing):
            return {}
        # A halted (e-stopped / IMU / mux) or link-dead robot is out of play: left in, a frozen robot would keep
        # the Coach's possession or first-to-ball and the live one would shadow it (sim: 65 s in defend).
        seen = {k: o for k, o in world.robots.items()
                if k in self.playing and k in self.brains and not self.out_of_play(k)}
        try:
            return self.coach.update(replace(world, robots=seen), self.params)
        except Exception as e:  # noqa: BLE001 - a Coach bug must not stop the loop: both brains play alone
            if type(e).__name__ not in self._coach_errs:
                self._coach_errs.add(type(e).__name__)
                self.say(f"coach error (each robot plays alone): {type(e).__name__}: {e}")
            return {}

    def _robot_back_cap(self, rid: str) -> float | None:
        """The walker's backward cap (max_vx_backward) the robot reported in fcctl status (--back-cap, default 0.3),
        or None when unknown (sim, no status yet, older fcctl)."""
        v = (self.robot_status.get(rid) or {}).get("back_cap")
        lo, hi = STACK_BACK_CAP
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not lo <= v <= hi:
            return None
        return float(v)

    def _with_back_cap(self, rid: str, params: dict) -> dict:
        """params with brain.shape's backward clamp (max_vx_back) = the robot's reported walker cap, so a stack
        started with --back-cap is really used; unknown -> unchanged (brain TUNE 0.3, the stock walker value)."""
        cap = self._robot_back_cap(rid)
        return params if cap is None else {**params, "max_vx_back": cap}

    def _brain(self, rid: str) -> Brain:
        """The brain driving this robot now: autoplay's own (its team = the goal it attacks), else the robot's."""
        if self.auto_brain is not None and self.mode == "autoplay" and rid == (self.test or {}).get("robot"):
            return self.auto_brain
        return self.brains[rid]

    def _pipeline_cmd(self, test: dict, fresh: bool, now: float) -> tuple[Cmd, dict, str]:
        """step / deadman phases by elapsed time. Losing the tag aborts (see _check_test)."""
        el, name = now - test["t0"], test["name"]
        dbg = {"role": name, "target": None}
        if name == "step":
            secs = test["secs"]
            ph = "pre" if el < STEP_PRE_S else "cmd" if el < STEP_PRE_S + secs else "settle"
            if ph == "cmd" and "t_cmd0" not in test:
                test["t_cmd0"] = now
            if ph == "settle" and "t_cmd1" not in test:
                test["t_cmd1"] = now
            want = Cmd(*test["cmd"], "step") if ph == "cmd" else Cmd.stop(f"step:{ph}")
        else:
            drive = self.params["deadman_drive_s"]
            ph = "pre" if el < DEADMAN_PRE_S else "drive" if el < DEADMAN_PRE_S + drive else "mute"
            if ph == "mute" and "t_mute" not in test:
                test["t_mute"] = test.get("last_sent_t", now)   # time of the last packet that went out
            want = Cmd(test["vx"], 0.0, 0.0, "deadman") if ph == "drive" else Cmd.stop(f"deadman:{ph}")
        test["phase"] = ph
        dbg["phase"] = ph
        if not fresh and ph != "mute" and ph != "settle":
            test.setdefault("abort", "lost_tag")
            return Cmd.stop("stale"), dbg, "app"
        return want, dbg, "app"

    # ---- test bookkeeping --------------------------------------------------------
    def _sync_field(self) -> None:
        """field_from_camera: length/width from the corner-tag calibration (resizes the shared
        Field in place). Calibration lost: keep the last measured size. Param off: field.json."""
        want, src = self.field_json, "field.json"
        if self.params.get("field_from_camera", True):
            size = self.eye.calibrated_size()
            if size and 1.0 <= size[0] <= 10.0 and 0.8 <= size[1] <= 8.0:
                want, src = size, "camera"
            elif self.field_source == "camera":
                return
        if abs(want[0] - self.fit_size[0]) > 0.005 or abs(want[1] - self.fit_size[1]) > 0.005 or src != self.field_source:
            if self.test is not None:   # never resize the live field under a match / show / test: next idle tick
                self._throttled("field-frozen", f"field {want[0]:.2f} x {want[1]:.2f} m from {src}: applied when"
                                f" {self.test.get('name')} ends (field kept at {self.fit_size[0]:.2f} x"
                                f" {self.fit_size[1]:.2f} m meanwhile)", every=30.0)
                return
            self.fit_size = (float(want[0]), float(want[1]))
            self.field_source = src
            self._apply_goals()
            self.say(f"field {self.fit_size[0]:.2f} x {self.fit_size[1]:.2f} m from {src}"
                     + (f" (goal mouth {self.field.goal_width:.2f} m from field.json)" if not self.goal_edit else
                        f" (goals edited: {GOALS.describe(self.goal_edit)}; play field {self.field.length:.2f} m goal to goal)"))

    # ---- goal edits (goals.py; ops goals.*; idle + camera only) ---------------------------------------
    def _apply_goals(self) -> None:
        """Play frame + the shared Field from the fit and the edit (resized in place: every holder sees it)."""
        self.pframe = GOALS.PlayFrame.build(self.fit_size[0], self.goal_edit)
        self.field.resize(self.pframe.length, self.fit_size[1])
        self.field.goal_width = float(self.goal_edit.get("goal_width", self.goal_width_json))

    def goals_busy(self, what: str = "edit goals") -> str | None:
        """Why goals (or the field size) cannot be changed now (None = they can). Caller holds the lock."""
        if self.eye is None:
            return "camera only: goals follow the field camera"
        if self.mode != "idle" or self.test is not None or self.flow is not None:
            return f"{(self.test or {}).get('name') or self.mode} is running: {what} only while idle"
        return None

    def field_size(self, length: float, width: float) -> dict:
        """op field.size: the field measured between corner-tag centres into field.json (length, width; other keys and
        goal_edit kept), live without a restart: the fallback size, and the rectangle the next Fit field puts the
        corner tags on (eye_fit_measured_field). A calibrated camera keeps its fitted size until that Fit field."""
        (l0, l1), (w0, w1) = FIELD_SIZE_M
        length, width = round(float(length), 3), round(float(width), 3)
        if not (l0 <= length <= l1 and w0 <= width <= w1):
            return {"ok": False, "error": f"field must be {l0:g}-{l1:g} m long and {w0:g}-{w1:g} m wide"}
        with self.lock:
            why = self.goals_busy("change the field size")
            if why:
                return {"ok": False, "error": why}
            try:
                save_field_size(self.field_path, length, width)
            except (OSError, ValueError) as e:
                return {"ok": False, "error": f"not saved: {e}"}
            self.field_json = (length, width)
            if hasattr(self.eye, "_cfg_size"):   # the eye's copy of field.json's size (eye.py: Fit field's rectangle)
                self.eye._cfg_size = (length, width)
                self.eye.field.resize(length, width)
            self._sync_field()
            cam = self.field_source == "camera"
            measured = bool(self.params.get("eye_fit_measured_field", False))
            fit = cam and measured and (abs(self.fit_size[0] - length) > 0.005 or abs(self.fit_size[1] - width) > 0.005)
            self.say(f"field size {length:.2f} x {width:.2f} m (corner-tag centres) -> {self.field_path.name}"
                     + ("; Fit field to use it" if fit else ""))
            out = {"ok": True, "field_json": [length, width], "field": [round(self.field.length, 3),
                   round(self.field.width, 3)], "field_source": self.field_source, "fit_needed": fit}
            if cam and not measured:
                out["warnings"] = ["the camera fit measures the field itself (eye_fit_measured_field off): this size is "
                                   "only the fallback"]
            return out

    def goals_nudge(self, goal: str, dx: float = 0.0, dy: float = 0.0, dw: float = 0.0) -> dict:
        """op goals.nudge: move one goal mouth / widen both (m), live at once and not saved (goals_save). A step past
        the limits is clamped and the reply warns. Idle and camera only."""
        with self.lock:
            why = self.goals_busy()
            if why:
                return {"ok": False, "error": why}
            self.goal_edit, clamped = GOALS.nudge(self.goal_edit, goal, dx, dy, dw, self.goal_width_json)
            self._apply_goals()
            out = {"ok": True, "edit": self.goal_edit, "saved": self.goal_edit == self.goal_saved,
                   "field": [round(self.field.length, 3), round(self.field.width, 3), round(self.field.goal_width, 3)]}
            if clamped:
                out["warnings"] = [f"at the limit (goal lines / mouths +-{GOALS.LIM_M:.2f} m, width"
                                   f" {GOALS.WIDTH_M[0]:.2f}-{GOALS.WIDTH_M[1]:.2f} m): Fit field if it is that far off"]
            return out

    def goals_save(self, reset: bool = False) -> dict:
        """op goals.save / goals.reset: write the goal edit (reset: an empty one, applied live first) into field.json.
        Idle and camera only."""
        with self.lock:
            why = self.goals_busy()
            if why:
                return {"ok": False, "error": why}
            if reset:
                self.goal_edit = {}
                self._apply_goals()
            try:
                GOALS.save_edit(self.field_path, self.goal_edit)
            except (OSError, ValueError) as e:
                return {"ok": False, "error": f"not saved: {e}"}
            self.goal_saved = dict(self.goal_edit)
            word = "reset to the fitted field" if reset else "saved"
            self.say(f"goals {word}: {GOALS.describe(self.goal_edit)} (play field {self.field.length:.2f} m goal to goal,"
                     f" mouth {self.field.goal_width:.2f} m) -> {self.field_path.name}", goal_edit=self.goal_edit)
            return {"ok": True, "edit": self.goal_edit, "saved": True, "path": str(self.field_path)}

    def goals_state(self) -> dict:
        """/state "goals": the edit, whether it is saved, and what the camera views draw (play frame). Caller holds the lock."""
        f, p = self.field, self.params
        margin = max(float(p.get("field_margin", 0.0)), float(p.get("wall_margin_m", 0.0)))
        why = self.goals_busy()
        return {"edit": self.goal_edit, "saved": self.goal_edit == self.goal_saved, "words": GOALS.describe(self.goal_edit),
                "editable": why is None, "reason": why, "default_width": self.goal_width_json,
                "step": [GOALS.STEP_M, GOALS.BIG_STEP_M],
                "geom": GOALS.geometry(self.pframe, self.fit_size[0], f.width, f.goal_width, f.goal_depth, margin,
                                       float(p.get("kickoff_x_frac", 0.27))) if self.eye is not None else None}

    def overlay(self) -> dict | None:
        """The eye's homographies (camera field frame -> image) composed with play -> camera, so the UI draws
        play-frame positions (world, targets, edited goals) on the picture."""
        ov = self.eye.overlay() if self.eye else None
        if not ov or self.pframe.identity:
            return ov
        a = self.pframe.affine()
        return {**ov, **{k: [[round(v, 9) for v in row] for row in GOALS.compose(ov[k], a)]
                         for k in ("floor", "tag") if k in ov}}

    def frame_jpeg(self) -> bytes | None:
        """/frame.jpg: the eye's annotated frame with the field overlay drawn on top (thick fence, keep-in band,
        goal mouths, centre, kickoff spots). Drawing problems fall back to the eye's own picture."""
        jpg = self.eye.jpeg() if self.eye else None
        if not jpg:
            return jpg
        try:
            with self.lock:
                ov, g = self.overlay(), self.goals_state()
            return draw_field_jpeg(jpg, ov, g) or jpg
        except Exception:  # noqa: BLE001 - a drawing bug must not take the picture away
            return jpg

    def _watch_eye(self) -> None:
        """CAMERA PAUSED (frozen feed / no frames): the eye stops refreshing observations, so robots
        go stale and stop by themselves; here it is logged, once per pause."""
        paused = bool(getattr(self.eye, "paused", False))
        if paused and not self._paused:
            self.say("CAMERA PAUSED: the overhead picture stopped changing (frozen phone feed?) - observations"
                     " are stale, robots stop; check the phone / camera app", camera_paused=True)
        elif self._paused and not paused:
            self.say("camera picture moving again", camera_paused=False)
        self._paused = paused

    def ball_track(self, since: float = -math.inf) -> list:
        """Raw ball sightings [(t_capture, x, y)] newer than `since` (for ctl rollcal)."""
        if self.eye is not None:
            return self.eye.ball_track(since)
        with self.lock:
            return [p for p in self._ball_track if p[0] > since]

    def ballcal(self, body: dict) -> dict:
        """Ball colour calibration on the live camera frame. body: {} auto-find, {x, y} pixel,
        {u, v} 0..1 of the frame, {show: true} report only; optional k (MAD multiplier)."""
        if self.eye is None:
            return {"ok": False, "error": "no camera (sim source)"}
        try:
            if body.get("show"):
                return {"ok": True, **self.eye.ball_show()}
            x, y = body.get("x"), body.get("y")
            if body.get("u") is not None and body.get("v") is not None:
                frame, _ = self.eye.frame()
                if frame is None:
                    raise ValueError("no camera frame yet")
                x, y = float(body["u"]) * frame.shape[1], float(body["v"]) * frame.shape[0]
            k = float(body.get("k", 3.0))
            prev, prev_src = self.eye.ball_colors(), self.eye.ball_color_source
            res = self.eye.ball_calibrate(None if x is None else float(x), None if y is None else float(y), k)
            if getattr(self.eye, "synthetic", False):   # never overwrite the floor calibration from a rendered ball
                return {"ok": True, **res, "saved": None, "warnings": ["synthetic video: range not saved"]}
            from . import ballcal
            with self.lock:
                b = self._balls()
                other = ballcal.other_ball(res["colors"], b)
                if other:   # never turn one saved ball into another (its radius would stay the old ball's)
                    self.eye.set_ball_colors(prev)
                    self.eye.ball_color_source = prev_src
                    return {"ok": False, "error": f"that colour is the {other} ball's, but the active ball is "
                                                  f"{b['active']}: switch Ball to {other.title()} first, then pick"}
            stamp = time.strftime("%Y-%m-%d %H:%M:%S")
            ballcal.save(self.ball_color_path, res["colors"], how=res["how"], u=res["u"], v=res["v"], k=k, saved=stamp)
            res["saved"] = str(self.ball_color_path)
            with self.lock:   # the active ball profile keeps the new colour too
                b = self._balls()
                b["profiles"][b["active"]].update(colors=res["colors"], how=f"picked ({res['how']} at "
                                                  f"{res['u']:.0f},{res['v']:.0f})", saved=stamp)
                ballcal.save_profiles(self.ball_profiles_path, b)
                res["profile"] = b["active"]
            warn = ballcal.overlap_warnings(res["colors"], getattr(self.eye, "robot_colors", {}))
            if (res.get("candidates") or 0) > 1:
                warn.append(f"{res['candidates']} ball-coloured patches in the field: a robot or the floor may share "
                            "the ball's colour (check the camera view, pick again on the ball)")
            if warn:
                res["warnings"] = warn
            self.say(f"ball colour calibrated ({res['how']} at {res['u']:.0f},{res['v']:.0f}): {res['colors']}"
                     f", {res['candidates']} candidate(s)"
                     + (f", covers {res['cover']:.0%} of the ball (pick {res['cover_before']:.0%})"
                        if res.get("cover") is not None else ""))
            return {"ok": True, **res}
        except (ValueError, TypeError) as e:
            return {"ok": False, "error": str(e)}

    # ---- ball profiles: purple / orange saved side by side (ballcal.py), switched on the camera card ----
    def _balls(self) -> dict:
        """The ball profiles (loaded once; a missing file starts from the ball in use now). Caller holds the lock."""
        if self._ball_profiles is None:
            from . import ballcal
            cols = self.eye.ball_colors() if self.eye is not None else ballcal.load(self.ball_color_path)
            self._ball_profiles = ballcal.load_profiles(self.ball_profiles_path, cols, self.field.ball_radius)
        return self._ball_profiles

    def _ball_radius_from_profile(self) -> list[str]:
        """At start, before the Eye and sim read it: the active ball profile (ball_profiles.json) is the one source of
        the ball's radius; field.json "ball_radius" is a copy for whatever reads field.json alone. A copy that
        disagrees (a hand edit) loses, and the returned note says so."""
        from . import ballcal
        b = ballcal.load_profiles(self.ball_profiles_path, ballcal.load(self.ball_color_path), self.field.ball_radius)
        r = float(b["profiles"][b["active"]]["radius"])
        if abs(r - self.field.ball_radius) < 5e-4:
            return []
        old, self.field.ball_radius = self.field.ball_radius, r
        return [f"ball: field.json ball_radius {old:.3f} m differs from the active ball ({b['active']}, {r:.3f} m): "
                f"using {r:.3f} m (set the size on the camera card, not in field.json)"]

    def _ball_colors_from_profile(self) -> None:
        """At start, once the Eye exists: the active profile's colours, if ball_color.json (the Eye's copy) differs."""
        if self.eye is None or getattr(self.eye, "synthetic", False) or not hasattr(self.eye, "set_ball_colors"):
            return   # (a replay or test eye without live colours)
        with self.lock:
            b = self._balls()
            name, cols = b["active"], b["profiles"][b["active"]]["colors"]
            if cols and cols != self.eye.ball_colors():
                self.eye.set_ball_colors(cols)
                self.eye.ball_color_source = f"ball profile {name}"
                self._ball_notes.append(f"ball: ball_color.json differs from the active ball ({name}): using {name}'s "
                                        f"colours {cols}")

    def ball_busy(self) -> str | None:
        """Why the ball cannot be switched now (None = it can). Caller holds the lock."""
        return None if self.mode == "idle" else f"{self.mode} is running: change the ball only while idle"

    def ball_state(self) -> dict:
        """Active ball profile, its radius and colour warnings for the UI. Caller holds the lock."""
        from . import ballcal
        b = self._balls()
        p = b["profiles"][b["active"]]
        robots = getattr(self.eye, "robot_colors", {}) if self.eye is not None else {}
        cols = self.eye.ball_colors() if self.eye is not None else p["colors"]
        warn = ballcal.overlap_warnings(cols, robots) if self.eye is not None else []
        if self.eye is not None and not cols:
            warn.append(f"no colour for the {b['active']} ball: pick colour, then click the ball")
        return {"profile": b["active"], "profiles": list(ballcal.PROFILES), "radius": self.field.ball_radius,
                "how": p.get("how", ""), "saved": p.get("saved"), "warnings": warn,
                "unchecked": [r.id for r in self.all_robots if self.eye is not None and not robots.get(r.id)],
                "busy": self.ball_busy()}

    def _apply_ball(self, colors: list[dict] | None, radius: float, why: str) -> None:
        """The ball live everywhere: Field.ball_radius (brains, sim, referee, UI share it), the Eye's ball height and
        expected size, and (camera, not the synthetic renderer) its colour. Caller holds the lock."""
        from . import ballcal
        self.field.ball_radius = float(radius)
        if self.eye is not None:
            ballcal.set_eye_radius(self.eye, radius)
            if colors is not None and not getattr(self.eye, "synthetic", False):
                self.eye.set_ball_colors(colors)
                self.eye.ball_color_source = why

    def _save_ball(self, colors: bool) -> None:
        """Profiles file, plus the active ball where the Eye / brain / sim read it at startup. Caller holds the lock."""
        from . import ballcal
        b = self._balls()
        p = b["profiles"][b["active"]]
        ballcal.save_profiles(self.ball_profiles_path, b)
        ballcal.save_field_radius(self.field_path, p["radius"])
        if colors and p["colors"] and not getattr(self.eye, "synthetic", False):
            ballcal.save(self.ball_color_path, p["colors"], how=f"ball profile {b['active']}: {p.get('how', '')}",
                         profile=b["active"], saved=p.get("saved") or time.strftime("%Y-%m-%d %H:%M:%S"))

    def ball_use(self, name: str) -> dict:
        """op ball.use: switch to a saved ball profile (colour + radius), live and saved. Idle only."""
        with self.lock:
            why = self.ball_busy()
            if why:
                return {"ok": False, "error": why}
            b = self._balls()
            if name not in b["profiles"]:
                return {"ok": False, "error": f"unknown ball {name!r} (have {sorted(b['profiles'])})"}
            b["active"] = name
            p = b["profiles"][name]
            self._apply_ball(p["colors"], p["radius"], f"ball profile {name}")
            try:
                self._save_ball(colors=True)
            except (OSError, ValueError) as e:
                return {"ok": False, "error": f"switched live but not saved: {e}"}
            st = self.ball_state()
        self.say(f"ball: {name}, radius {p['radius'] * 100:.1f} cm")
        return {"ok": True, "ball": st, **({"warnings": st["warnings"]} if st["warnings"] else {})}

    def ball_set_radius(self, cm: float) -> dict:
        """op ball.radius: the active ball's radius in cm, live (eye ball height, brains, sim) and saved. Idle only."""
        from . import ballcal
        r = float(cm) / 100.0
        lo, hi = ballcal.RADIUS_LIMITS
        if not lo <= r <= hi:
            return {"ok": False, "error": f"radius must be {lo * 100:.0f}-{hi * 100:.0f} cm"}
        with self.lock:
            why = self.ball_busy()
            if why:
                return {"ok": False, "error": why}
            b = self._balls()
            b["profiles"][b["active"]]["radius"] = round(r, 4)
            self._apply_ball(None, round(r, 4), "")
            try:
                self._save_ball(colors=False)
            except (OSError, ValueError) as e:
                return {"ok": False, "error": f"set live but not saved: {e}"}
            st = self.ball_state()
        self.say(f"ball {b['active']}: radius {r * 100:.1f} cm")
        return {"ok": True, "ball": st}

    def ball_pick(self, u: float, v: float) -> dict:
        """op ball.pick: sample the active ball's colour at (u, v) in [0, 1] of the camera frame (ballcal), live and
        saved into the active profile and ball_color.json. Idle only."""
        with self.lock:
            why = self.ball_busy()
        if why:
            return {"ok": False, "error": why}
        return self.ballcal({"u": float(u), "v": float(v)})

    def robotcal(self, body: dict) -> dict:
        """Robot tag-board colour (eye blob tracking) from the live frame. body: {robot, k?} calibrate
        (robot still and its tag in view), {robot, show: true} report only. Saved to robot_colors.json."""
        if self.eye is None:
            return {"ok": False, "error": "no camera (sim source)"}
        try:
            rid = str(body.get("robot") or "")
            if body.get("show"):
                return {"ok": True, **self.eye.robot_show(rid)}
            k = float(body.get("k", 3.0))
            res = self.eye.robot_calibrate(rid, k)
            if getattr(self.eye, "synthetic", False):
                return {"ok": True, **res, "saved": None, "warnings": ["synthetic video: colour not saved"]}
            from .eye import ROBOT_COLORS_PATH, save_robot_colors
            path = getattr(self, "robot_colors_path", ROBOT_COLORS_PATH)
            save_robot_colors(path, rid, res["colors"], how=f"robotcal tag {res['tag']} at {res['u']:.0f},{res['v']:.0f}",
                              k=k, saved=time.strftime("%Y-%m-%d %H:%M:%S"))
            res["saved"] = str(path)
            self.say(f"robot {rid} board colour calibrated: {res['colors']}, {res['candidates']} candidate(s)")
            return {"ok": True, **res}
        except (ValueError, TypeError) as e:
            return {"ok": False, "error": str(e)}

    def recalibrate(self, timeout: float = 8.0) -> dict:
        """op eye.recalibrate: the eye's full re-fit (lens + field size + camera pose) from the four corner tags on
        an empty field, then the field size follows (_sync_field). Idle only: it can change the field size."""
        if self.eye is None or not hasattr(self.eye, "recalibrate"):
            return {"ok": False, "error": "no camera (sim source)"}
        with self.lock:
            if self.mode != "idle":
                return {"ok": False, "error": f"{self.mode} is running: recalibrate only while idle (Stop / End match first)"}
        self.say("eye: full re-fit requested (empty field, corner tags in view)")
        res = self.eye.recalibrate(timeout=timeout)   # blocks up to timeout + 5 s; outside the lock (the loop runs on)
        msg = str(res.get("message") or ("re-fit ok" if res.get("ok") else "re-fit failed"))
        self.say(f"eye recalibrate: {msg}", cal=res.get("cal"))
        with self.lock:
            self._sync_field()
            out = {"ok": bool(res.get("ok")), "message": msg, "cal": res.get("cal"),
                   "field": [round(self.field.length, 3), round(self.field.width, 3)], "field_source": self.field_source}
        if not out["ok"]:
            out["error"] = msg
        return out

    # ---- end of tick: goals, the running test's rules, the match flow ---------------------------------
    def _goal_events(self, world: World | None, now: float) -> list[str]:
        """Teams that scored since last tick."""
        if self.sim is not None:
            new = self.sim.events[self._sim_ev_n:]
            self._sim_ev_n = len(self.sim.events)
            return [ev["team"] for ev in new if ev.get("type") == "goal" and ev.get("team") in ("blue", "red")]
        # Camera: the goalie test's rule (ShotCounter.goal_seen): the whole ball in the goal for 2 fixes, entered
        # through the mouth (+ MOUTH_M); once per goal (re-armed when the ball is back in play).
        return ["red" if defender == "blue" else "blue"
                for defender, sc in self._goal_refs.items() if sc.goal_seen(now, world)]

    def _check_test(self, world: World | None, now: float) -> None:
        """End of the tick (lock held): count this tick's goals, then apply the running run's own rules for progress
        and its end. A Play-screen match goes to _flow_tick, autoplay and warm-up to theirs; the other tests end here
        through _finish(result, summary fields)."""
        goals = self._goal_events(world, now)
        if self.test and self.test.get("flow") and self.flow:
            return self._flow_tick(world, now, goals)
        for team in goals:
            self.score[team] += 1
            self.say(f"GOAL {team}  ({self.score['blue']}-{self.score['red']})", team=team)
        t = self.test
        if not t:
            return
        el = now - t["t0"]
        name = t["name"]
        if name == "autoplay" and self.auto:
            return self._auto_tick(t, world, now, goals)
        if name == "warmup" and self.warm:
            return self._warm_tick(t, world, now)
        if name == "push_ball":
            team = self.cfg[t["robot"]].team
            if goals:
                res = "goal" if team in goals else "own_goal"
                self._finish(res, time_s=round(el, 2), ball=world_json(world, now)["ball"] if world else None)
            elif el > t.get("seconds", self.params["test_timeout_s"]):
                self._finish("timeout", time_s=round(el, 2))
        elif name == "goalie":
            team = self.cfg[t["robot"]].team
            t.setdefault("conceded", 0)
            t.setdefault("saved", 0)
            t.setdefault("shot_t0", t["t0"])
            conceded = sum(1 for g in goals if g != team)
            t["conceded"] += conceded
            if self.sim is not None:
                # sim: a fresh shot every goalie_shot_s; no goal by then = saved
                if conceded or now - t["shot_t0"] > self.params["goalie_shot_s"]:
                    t["saved"] += 0 if conceded else 1
                    t["shot_t0"] = now
                    self._reset_sim("shot_on_goal", [t["robot"]])
            else:
                # camera: shots and goals judged from the ball track (ShotCounter), not the referee
                sc = self._shots if self._shots is not None and self._shots.team == team else None
                if sc is None:
                    sc = self._shots = ShotCounter(team, self.field, self.params)
                for shot in sc.update(now, world, t["robot"]):
                    self.say(f"shot on {team}'s goal: {shot['result'].upper()}"
                             + (f" ({shot['v']} m/s at y {shot['y']})" if shot.get("v") is not None else " (not seen coming)")
                             + (" - rolled in late" if shot.get("late") else ""), shot=shot)
                t.update(sc.counts())
            if el > t.get("seconds", self.params["test_timeout_s"]):
                if self.sim is not None:
                    self._finish("done", conceded=t["conceded"], saved=t["saved"], shots=t["conceded"] + t["saved"],
                                 time_s=round(el, 2))
                else:
                    c = self._shots.counts() if self._shots else {}
                    self._finish("done", conceded=t["conceded"], saved=c.get("saved", 0), shots=c.get("shots", 0),
                                 missed=c.get("missed", 0), unclear=c.get("unclear", 0),
                                 shot_log=self._shots.log if self._shots else [], time_s=round(el, 2))
        elif name == "match":
            if el > self.params["match_s"]:
                self._finish("full_time", score={k: self.score[k] - t["score0"][k] for k in self.score},
                             time_s=round(el, 1))
        elif name == "goto":
            me = world.robots.get(t["robot"]) if world else None
            if me is not None:
                t["last_pose"] = [me.pose.x, me.pose.y, me.pose.yaw]
                if t.get("start") is None:  # e.g. the sim was just reset
                    t["start"] = t["last_pose"][:2]
            if t.get("done_since") and now - t["done_since"] > 0.5:
                self._finish("reached", **self._goto_report(t, el))
            elif el > self.params["test_timeout_s"]:
                self._finish("timeout", **self._goto_report(t, el))
        elif name in ("step", "deadman"):
            me = world.robots.get(t["robot"]) if world else None
            if me is not None and (not t["obs"] or me.t > t["obs"][-1][0]):
                t["obs"].append((me.t, me.pose.x, me.pose.y, me.pose.yaw))
                f = self.field
                if t.get("phase") in ("cmd", "drive") and "abort" not in t and (
                        abs(me.pose.x) > f.length / 2 + 0.05 or abs(me.pose.y) > f.width / 2 + 0.05):
                    # past the field edge, open loop, no guards: an emergency, not the ramped end of a run
                    t["abort"] = "edge"
                    self._hard_stop("edge", [t["robot"]])
            if name == "step":
                over = el > STEP_PRE_S + t["secs"] + self.params["step_settle_s"]
                if t.get("abort") or over:
                    rep = analyze_step(t["obs"], [s for s in t["sent"] if s[0] >= t.get("t_cmd0", now)],
                                       t.get("t_cmd0", now), t.get("t_cmd1", now), t["cmd"])
                    rep["cmd_asked"] = t["cmd_asked"]
                    res = rep.pop("result")
                    self._finish(t.get("abort") or res, time_s=round(el, 2), **rep)
            else:
                over = el > DEADMAN_PRE_S + self.params["deadman_drive_s"] + t["mute_s"]
                if t.get("abort") or over:
                    rep = analyze_deadman(t["obs"], t.get("t_mute"))
                    rep.update(vx=t["vx"], mute_s=t["mute_s"], ttl_s=self.params.get("ttl_s"),
                               emulated=self.sim is not None)
                    res = rep.pop("result")
                    self._finish(t.get("abort") or res, time_s=round(el, 2), **rep)

    def _flow_tick(self, world: World | None, now: float, goals: list[str]) -> None:
        """One tick of a Play-screen match: MatchFlow.update and its events (free-kick result, goal, play, pause
        timeout, full time), a pause when the camera sees no playing robot, fresh brain memory on the phase changes
        that need it, and in the sim the stand-ins for the operator and referee (free kick, ball back on its spot)."""
        f, t = self.flow, self.test
        before = f.phase
        if f.phase == "paused":       # a Get up / Ready running for a playing robot holds the pause auto-end clock
            if any((self.ops.get(rid) or {}).get("running") for rid in f.cfg):
                f.hold_pause(now)
            else:
                f.pause_held = False
        kicks = {rid: self._kick_status(rid) for rid in f.cfg} if f.fk else None
        out = self._out_of_kickoff(world, now)
        if f.phase == "free_kick":   # ride out a short link gap as play does (LINK_PAUSE_S); a longer drop abandons it
            out = {r: w for r, w in out.items()
                   if w != "no_link" or now - self.link_lost_t.get(r, -math.inf) >= LINK_PAUSE_S}
        for ev in f.update(now, self._dt, world, self.debug, goals, self.params, out=out,
                           kicks=kicks):
            if ev.startswith("free_kick:"):
                self._free_kick_said(f)
            elif ev.startswith("goal:"):
                team = ev[5:]
                self.say(f"GOAL {team}  ({f.score['blue']}-{f.score['red']})", team=team, clock=f.clock)
                self.ticker.add(None, team, f"GOAL! {team.capitalize()} scores  {f.score['blue']}-{f.score['red']}", "goal")
            elif ev == "play":
                self._reset_brains()
                self.ticker.clear()
            elif ev == "pause_timeout":   # nobody resumed: end it like End match (never moves a robot)
                why = f"ended after {self._pause_end_words()} pause"
                self.say(f"match {why} ({f.pause_why}) at {f.score['blue']}-{f.score['red']}", ended_why=why)
                self.ticker.add(None, None, f"Match {why}  {f.score['blue']}-{f.score['red']}", "goal")
                self._finish("ended", score=dict(f.score), touches=f.touches, goals=f.goals, ended_why=why,
                             pause_why=f.pause_why, time_s=round(now - t["t0"], 1))
                return
            elif ev == "full_time":
                self.ticker.add(None, None, f"Full time  {f.score['blue']}-{f.score['red']}", "goal")
                self._finish("full_time", score=dict(f.score), touches=f.touches, goals=f.goals,
                             time_s=round(now - t["t0"], 1))
                return
        if f.phase in ("countdown", "play") and all(now - self._seen_t.get(r, -math.inf) > KICKOFF_ABSENT_S for r in f.cfg):
            self._pause_match("NO CAMERA: no robot seen")    # the camera is gone: nobody can play, the clock stops
        self.score = dict(f.score)
        if f.phase != before:
            if f.phase == "celebrate":
                g = f.goals[-1] if f.goals else {}
                self.say(f"celebrate: {g.get('team')} {self.params.get('celebrate_style')}", scorer=g.get("team"))
            if f.phase in ("celebrate", "kickoff", "free_kick"):   # fresh goto memory (goto_done latch), ramp from what went out
                self._reset_brains()
        # a new free-kick walk (start, or Resume restarting it with a new aim) also needs fresh goto memory: Resume
        # changes the phase outside this tick, so the phase test above misses it
        if f.phase == "free_kick" and f.fk and f.fk["stage"] == "walk" and t.get("fk_walk") != f.fk["id"]:
            t["fk_walk"] = f.fk["id"]
            self._reset_brains()
        in_fk = f.phase == "free_kick" or (f.phase == "paused" and f.paused_from == "free_kick")
        if self.sim is not None and not in_fk and "keep_ball0" in t:   # free kick over (also by Resume, Reset or Who
            self.sim.keep_ball = t.pop("keep_ball0")                   # plays): the match's own keep_ball again
        if self.sim is not None and f.phase == "free_kick" and f.fk:
            self._sim_free_kick(f, t, now)
        # sim referee: robots in position but the ball is not at the centre -> put it back (kickoff reset). With
        # keep_ball (show matches: robots must not teleport during a celebration) it only places the ball, like the
        # operator; a ball left in a net / off the field waiting for a restart is placed at the centre too.
        sim_ref = self.sim and ((f.phase == "kickoff" and f.in_pos and all(f.in_pos.values()) and not f.ball_ok)
                                or (f.phase == "restart" and self.sim.keep_ball and not f.ball_ok))
        if sim_ref:
            if now - t.setdefault("ref_wait", now) > (1.0 if f.phase == "kickoff" else 3.0):
                if self.sim.keep_ball or f.ball_spot != (0.0, 0.0):
                    self.sim.kick(f.ball_spot[0], f.ball_spot[1], 0.0, 0.0)
                    self.say("sim: the operator puts the ball on the kickoff spot")
                else:
                    self._reset_sim("kickoff", list(f.cfg))
                t.pop("ref_wait", None)
        else:
            t.pop("ref_wait", None)

    def _free_kick_said(self, f: MatchFlow) -> None:
        """The free-kick result: one ticker line, one run-log event."""
        fk = f.fk
        k, g, res = team_name(fk["kicker"]), team_name(fk["goalie"]), fk["result"]
        text = (f"Free kick: GOAL! {k} gets the first ball" if res == "goal"
                else f"Free kick: SAVED by {g}! {g} gets the first ball" if res == "saved"
                else f"Free kick: no goal. {g} gets the first ball" if res == "missed"
                else "Free kick did not happen: normal kickoff")
        self.ticker.add(None, fk["winner"], text, "goal")
        self.say(f"{text} ({res}: {fk['why']})")
        if self.run:
            self.run.event({"type": "free_kick", "result": res, "winner": fk["winner"], "kicker": fk["kicker"],
                            "foot": fk["foot"], "aim_y": round(fk["aim_y"], 3), "why": fk["why"]})

    def _sim_free_kick(self, f: MatchFlow, t: dict, now: float) -> None:
        """Sim referee for the free kick: the operator holds the ball off the field of play while the kicker walks,
        puts it at the kicker's paw once it stands, presses KICK, and END FREE KICK after the result."""
        fk, sim = f.fk, self.sim
        st, el = fk["stage"], now - fk["t"]
        if st == "walk" and t.get("fk_park") != fk["id"]:
            t["fk_park"] = fk["id"]
            s = 1.0 if fk["goalie"] == "red" else -1.0       # park it in the kicker's own back corner, north side
            hl, hw = self.field.length / 2, self.field.width / 2
            sim.kick(-s * (hl - 0.4), hw - 0.35, 0.0, 0.0)
            self.say("sim: the operator holds the ball while the kicker walks to the free-kick spot")
        elif st == "place" and el >= SIM_FK_PLACE_S and t.get("fk_placed") != fk["id"]:
            b = sim.bots.get(fk["krid"])
            if b is not None:
                t["fk_placed"] = fk["id"]
                px, py = PAW[fk["foot"]]
                c, sn = math.cos(b.yaw), math.sin(b.yaw)
                sim.kick(b.x + c * px - sn * py, b.y + sn * px + c * py, 0.0, 0.0)
                self.say(f"sim: the operator puts the ball at {team_name(fk['kicker'])}'s {fk['foot']} paw")
        elif st == "place" and t.get("fk_go") != fk["id"] and el >= SIM_FK_PLACE_S and (
                (fk["kick"] or {}).get("phase") == "armed" or el >= SIM_FK_PLACE_S + SIM_FK_GO_S):
            t["fk_go"] = fk["id"]
            if f.force_start(now):
                self.say(f"sim: the operator presses KICK (ball {fk['ball_off_m']} m off the paw)")
        elif st == "result" and el >= SIM_FK_END_S and f._kick_over() and t.get("fk_end") != fk["id"]:
            t["fk_end"] = fk["id"]
            if f.end_free_kick(now):
                self._reset_brains()
                self.say("sim: the operator presses END FREE KICK")

    # ---- leg kick (free kick) ------------------------------------------------------------------
    def _kick_status(self, rid: str) -> dict | None:
        """The robot's latest kick status (the bridge ack "kick" block, or the sim's emulator), None if none."""
        if self.sim is not None:
            return self.sim.kick_status(rid)
        k = ((self._lstat.get(rid) or {}).get("extra") or {}).get("kick")
        return k if isinstance(k, dict) else None

    def _kick_over(self, rid: str, kid: str) -> bool:
        """The robot reports kick `kid` in a terminal phase (done / aborted / failed / refused)."""
        k = self._kick_status(rid)
        return k is not None and k.get("id") == kid and k.get("phase") in KICK_TERMINAL

    def _kick_tick(self, now: float) -> dict[str, dict]:
        """Kick requests and aborts for this tick: {rid: kick value} for the link (the sim gets them directly).
        The request repeats every tick while the flow wants it (UDP can drop packets; the robot runs each id once).
        A kick the flow stops asking for while it runs gets an abort until it is over, KICK_ABORT_S at most."""
        out, want = {}, dict(self.kick_want)
        f = self.flow
        if f is not None and f.phase == "free_kick" and f.fk:
            # the flow's own ask: a robot held by the link gate (a short Wi-Fi gap) skips _decide, and its running
            # kick must not get an abort that arrives when the link is back
            for rid in f.cfg:
                if rid not in want:
                    kind, arg = f.command(rid)
                    if kind == "kick":
                        want[rid] = arg
        for rid, w in want.items():
            self._kick_live[rid] = w["id"]
            self._kick_abort.pop(rid, None)
            if self.sim is not None:
                self.sim.kick_request(rid, w["id"], w["side"], w.get("fire", True))
            else:
                out[rid] = dict(w)
        for rid, kid in list(self._kick_live.items()):
            if rid not in want:
                del self._kick_live[rid]
                if not self._kick_over(rid, kid):
                    self._kick_abort[rid] = {"id": kid, "t": now}
        for rid, a in list(self._kick_abort.items()):
            if self._kick_over(rid, a["id"]) or now - a["t"] > KICK_ABORT_S:
                del self._kick_abort[rid]
            elif self.sim is not None:
                self.sim.kick_abort(rid, a["id"])
            else:
                out[rid] = {"id": a["id"], "abort": True}
        return out

    def _kick_abort_now(self, rids: list[str] | None = None, send: bool = True) -> None:
        """Operator STOP / E-STOP: abort every kick in flight now (send: an abort packet at once, robot mode).
        Caller holds the lock."""
        now = time.monotonic()
        for rid, kid in list(self._kick_live.items()):
            if rids is None or rid in rids:
                del self._kick_live[rid]
                self._kick_abort[rid] = {"id": kid, "t": now}
        aborts = {rid: a for rid, a in self._kick_abort.items() if rids is None or rid in rids}
        if self.sim is not None:
            for rid, a in aborts.items():
                self.sim.kick_abort(rid, a["id"])
        elif self.link is not None and send and aborts:
            self.link.send({rid: Cmd.stop("stop") for rid in aborts},
                           kicks={rid: {"id": a["id"], "abort": True} for rid, a in aborts.items()})

    def free_kick_refusal(self, playing: list[str] | None = None) -> str | None:
        """Why a new match must not start with its free kick on the robot source: the kicker (toss: either robot)
        has no kick controller in its bridge ack. None = go. Caller holds the lock."""
        fk, playing = self.params.get("free_kick", "off"), self.playing if playing is None else playing
        if fk == "off" or self.link is None:
            return None
        teams = {self.cfg[r].team: r for r in playing}
        if len(playing) != 2 or sorted(teams) != ["blue", "red"]:
            return None
        for team in (sorted(teams) if fk == "toss" else [fk] if fk in teams else []):
            bridge = (self._lstat.get(teams[team]) or {}).get("bridge")
            if not (bridge.get("kick_ctl") if isinstance(bridge, dict) else None):
                return (f"Free kick: {team_name(team)}'s stack has no kick controller. Set the free kick before Home"
                        " (stack kick on), or set it off")
        return None

    def _out_of_kickoff(self, world: World | None, now: float) -> dict[str, str]:
        """Playing robots the kickoff must not wait for: halted / link-dead (they cannot walk to a spot) or not
        seen for KICKOFF_ABSENT_S (off the field or tag lost for good). {robot: reason}."""
        out, f = {}, self.flow
        for rid in (f.cfg if f else ()):
            why = self.out_of_play(rid)
            o = world.robots.get(rid) if world else None
            if o is not None:   # the eye drops a robot after eye.KEEP_ROBOT_S: keep its last sighting here
                self._seen_t[rid] = max(self._seen_t.get(rid, -math.inf), o.t)
            if not why and now - max(self._seen_t.get(rid, -math.inf), f.t_phase) > KICKOFF_ABSENT_S:
                why = "not seen"
            if why:
                out[rid] = why
        return out

    def _reset_brains(self) -> None:
        """Fresh brain memory (roles, latches, Coach); each brain's ramp starts from what last went out."""
        for rid, b in self.brains.items():
            b.reset()
            b.out = self.prev.get(rid, Cmd())
        self.coach.reset()

    def _warm_tick(self, t: dict, world: World | None, now: float) -> None:
        """One tick of the show warm-up: Warmup.update and its events; "done" ends the run."""
        w = self.warm
        evs = w.update(now, world, self.debug, self.params)
        for ev in evs:
            if ev.startswith("step:") and ev.endswith(":home"):    # fresh goto memory for each walk back
                rid = ev.split(":")[1]
                self.brains[rid].reset()
                self.brains[rid].out = self.prev.get(rid, Cmd())
            elif ev.startswith("recentre:"):
                self.say(f"warm-up: {ev[9:]} back to its spot early (fence margin / leash / other robot)")
        if "done" in evs:
            self.ticker.add(None, None, "Warm-up done: robots on their kickoff spots")
            return self._finish("done", **w.summary(now))
        t.update(steps={rid: st["step"] for rid, st in w.st.items()}, finishing=w.finishing)

    def _auto_tick(self, t: dict, world: World | None, now: float, goals: list[str]) -> None:
        """One tick of the autoplay test: AutoPlay.update and its events (log lines; fresh memory for the autoplay
        brain per phase, and its team = the goal it attacks set at each attack), the sim's person who rolls the ball
        out of a net, and the test dict fields the UI shows."""
        a, rid = self.auto, t["robot"]
        evs = a.update(now, world, goals)
        if "done" in evs:
            return self._finish("done", **a.summary(now))
        for ev in evs:
            if ev.startswith("goal:"):
                g = a.cur
                self.say(f"autoplay GOAL in the {ev[5:]} goal{' (own goal)' if g.get('own') else ''}"
                         f" after {g.get('attack_s')} s", goal=ev[5:], own=g.get("own"), attack_s=g.get("attack_s"))
            elif ev == "rolled":
                self.say("autoplay: ball back in the field (intervention)", interventions=a.interventions)
            elif ev == "attack":
                last = a.cycles[-1] if a.cycles else None
                self.say(f"autoplay: attack the {'east' if a.att_sign() > 0 else 'west'} goal"
                         + (f" (reset {last['reset']} in {last['reset_s']} s)" if last else ""), cycle=last)
            if ev.startswith("phase:") or ev == "attack":    # fresh brain memory per phase, ramp from what went out
                b = self.auto_brain
                if ev == "attack":
                    b.cfg = replace(self.cfg[rid], team=a.team)
                b.reset()
                b.out = self.prev.get(rid, Cmd())
        # sim: the person who rolls the ball out of the net once the banner has been up a while
        if (self.sim is not None and a.phase == "wait_ball" and a.out_long and a.wait_t is not None
                and now - a.wait_t >= a.p["out_s"] + SIM_HUMAN_S and not t.get("sim_rolled_t")):
            self._sim_roll_out(a)
            t["sim_rolled_t"] = now
            t["sim_rolls"] = t.get("sim_rolls", 0) + 1
        if a.phase != "wait_ball":
            t.pop("sim_rolled_t", None)
        s = a.json(now)
        t.update(phase=a.phase, words=s["words"], goals=s["goals"], own_goals=s["own_goals"], cycles=s["cycles"],
                 interventions=s["interventions"], banner=(a.banner or {}).get("text"), attacking=s["attacking"])

    def _sim_roll_out(self, a: AutoPlay) -> None:
        """Sim stand-in for the person: roll the ball from the goal mouth (or a random spot) back into the field."""
        r, f = self.sim.rng, self.field
        bx = self.sim.ball[0]
        s = (1.0 if bx > 0 else -1.0) if abs(bx) > 0.5 else r.choice((-1.0, 1.0))
        x, y = s * (f.length / 2 - 0.25), r.uniform(-0.3, 0.3)
        tx, ty = s * r.uniform(0.0, 0.5), r.uniform(-0.4, 0.4)
        self.sim.shoot(tx, ty, 0.0, x=x, y=y)
        self.say("sim: a person rolls the ball back onto the field")

    def _goto_report(self, t: dict, el: float) -> dict:
        """goto summary fields: final position error (pass under 0.08 m) and heading error against the asked yaw, or
        against the start -> target direction when no yaw was asked."""
        p, tgt = t.get("last_pose"), t["target"]
        if p is None:
            return {"time_s": round(el, 2), "pos_err_m": None}
        want_yaw = tgt[2] if len(tgt) > 2 and tgt[2] is not None else math.atan2(tgt[1] - t["start"][1], tgt[0] - t["start"][0]) if t.get("start") else None
        err = round(math.hypot(p[0] - tgt[0], p[1] - tgt[1]), 3)
        return {"time_s": round(el, 2), "target": tgt, "final": p, "pos_err_m": err,
                "heading_err_deg": None if want_yaw is None else round(math.degrees(wrap(p[2] - want_yaw)), 1),
                "pass": err < 0.08}

    def _reset_sim(self, scenario: str, robots: list[str] | None = None) -> None:
        """Sim.reset(scenario[, robots]); a scenario that fails falls back to kickoff. Sim events so far count as read."""
        try:
            if robots:
                self.sim.reset(scenario, robots=robots)
            else:
                self.sim.reset(scenario)
        except Exception as e:  # noqa: BLE001
            self.say(f"sim reset {scenario!r} failed ({e}); using kickoff")
            self.sim.reset("kickoff")
        self._sim_ev_n = len(self.sim.events)

    def _begin(self, name: str, robot: str | None, **extra) -> dict:
        """Start a test/mode with its own run log. Caller holds the lock."""
        if self.test:
            self._finish("replaced")
        self.test = {"name": name, "robot": robot, "t0": time.monotonic(), **extra}
        self._shots = None
        self.mode = name
        self._reset_brains()   # fresh role/latch memory for every run; the ramp goes on from what went out
        lstat = self.link_status()
        meta = {"test": name, "robot": robot, "source": self.source, "impl": self.impl_note,
                "field": asdict(self.field), "field_source": self.field_source,
                "goal_edit": self.goal_edit, "fit_size": list(self.fit_size),
                "active": [r.id for r in self.active], "extra": clean(extra),
                "preset": self.preset_name, "preset_modified": self.preset_modified(),
                "preset_profile": self.preset_profile, "preset_stack": self.preset_stack,
                "profile_running": {rid: st.get("profile") for rid, st in lstat.items()},
                "stack_running": {rid: {k: (self.robot_status.get(rid) or {}).get(k) for k in ("speed_cap", "back_cap", "heading_hold", "kick")}
                                  for rid in self.robot_status},
                "estops": clean(self.estops),
                "link": {rid: {"addr": st.get("addr"), "via": st.get("via"), "rtt_p95_ms": st.get("rtt_p95_ms")}
                         for rid, st in lstat.items()}}
        self.run = RunLog(name, dict(self.params), meta, root=self.runs_root)
        self.metrics = Metrics([r.id for r in self.active], time.monotonic(), self.loop_stats["overruns"], lstat)
        self.test["run_dir"] = str(self.run.dir)
        if self.eye is not None and self.params.get("record"):
            self.recorder = Recorder(self.run.dir / "overhead.mp4", self.eye.frame, fps=float(self.params["rec_fps"]))
        self.say(f"start {name}" + (f" ({robot})" if robot else "") + f" -> {self.run.dir.name}"
                 + (f" [preset {self.preset_name}]" if self.preset_name else ""))
        return self.test

    def _finish(self, result: str, **summary) -> None:
        """End the current test; summary.json written on a side thread. Caller holds the lock."""
        t, run, metrics = self.test, self.run, self.metrics
        self.test, self.run, self.metrics, self.mode = None, None, None, "idle"
        if self.recorder:
            self.recorder.stop()
            summary.setdefault("video", {"file": "overhead.mp4", "frames": self.recorder.frames,
                                         "format": self.recorder.kind, "error": self.recorder.error})
            self.recorder = None
        if self.flow is not None:
            self.last_match = {**self.flow.json(time.monotonic(), self.params), "result": result,
                               "ended_why": summary.get("ended_why")}
            self.flow = None
        if self.warm is not None:
            if t and t.get("name") == "warmup" and "recentres" not in summary:
                summary = {**self.warm.summary(time.monotonic()), **summary}
            self.warm = None
        if self.auto is not None:
            if t and t.get("name") == "autoplay" and "goals" not in summary:
                summary = {**self.auto.summary(time.monotonic()), **summary}
            self.auto = self.auto_brain = None
        if self.sim is not None and self.sim.keep_ball:
            self.sim.keep_ball = False
            if self.sim.netted:       # a ball left lying in the net would stay frozen: back to kickoff
                self._reset_sim("kickoff")
        self.teleop.clear()
        # An ended run is an ordinary stop: idle zeros ramp down from what went out (_decide). The emergency callers
        # (stop, estop, a loop error) send their zero burst and reset the ramp memory themselves.
        if not t:
            return
        m = metrics.summary(time.monotonic(), self.loop_stats["overruns"], self.link_status()) if metrics else None
        summary = clean({"result": result, "test": t.get("name"), "show": t.get("show"), "robot": t.get("robot"),
                         "preset": self.preset_name, **summary, "metrics": m})
        self.last_summary = {"run": run.dir.name if run else None, **summary}
        self.events.append({"t": time.strftime("%H:%M:%S"), "msg": f"end {t['name']}: {result}"})
        if run:
            run.event({"ev": f"end {result}"})
            self._finishing = threading.Thread(target=run.finish, args=(summary,), daemon=True)
            self._finishing.start()

    # ---- commands from the UI ------------------------------------------------------
    def action(self, body: dict) -> dict:
        """POST /action, the older route the ops registry also uses for a few handlers. body["action"]: stop, estop,
        estop_clear (sim), go (free play), teleop, reset (sim), score_reset, test, or a match action (_play_action).
        Replies {"ok": bool, "error"?: text, ...}."""
        a = body.get("action")
        if a == "stop":
            return self.stop()
        if a == "estop":
            return self.estop(body.get("robot"))
        with self.lock:
            if a == "estop_clear":
                return self._estop_clear_sim(body.get("robot"))
            if a == "go":
                if self.flow is not None:
                    return self._match_running()
                self._begin("play", None)
                return {"ok": True}
            if a == "teleop":
                rid = body.get("robot")
                if self.mode != "drive" or rid != (self.test or {}).get("robot"):
                    return {"ok": False, "error": "not in drive mode for that robot"}
                c = lambda k: max(-1.0, min(1.0, float(body.get(k, 0) or 0)))  # noqa: E731
                self.teleop[rid] = (c("vx"), c("vy"), c("wz"), time.monotonic())
                return {"ok": True}
            if a == "reset":
                if not self.sim:
                    return {"ok": False, "error": "reset is sim only"}
                self._reset_sim(body.get("scenario") or "kickoff")
                return {"ok": True}
            if a == "score_reset":
                self.score = {"blue": 0, "red": 0}
                return {"ok": True}
            if a == "test":
                return self._start_test(body)
            if a in ("kickoff", "play_here", "start_now", "kick", "end_free_kick", "pause", "resume", "reposition",
                     "touch", "variant", "job", "end"):
                return self._play_action(a, body)
        return {"ok": False, "error": f"unknown action {a!r}"}

    def _play_action(self, a: str, body: dict) -> dict:
        """Play screen controls. Caller holds the lock."""
        now, f = time.monotonic(), self.flow
        active = [r.id for r in self.active]
        if a == "variant":
            opts = variants(active)
            want = body.get("playing")
            if want is None:
                i = next((k for k, v in enumerate(opts) if v == self.playing), -1)
                want = opts[(i + 1) % len(opts)]
            if not (isinstance(want, list) and want and all(w in active for w in want)):
                return {"ok": False, "error": f"playing must be a non-empty list of active robots, e.g. {opts}"}
            self.playing = [rid for rid in active if rid in want]
            if self.sim:
                self._reset_sim("kickoff", self.playing if len(self.playing) < len(self.all_robots) else None)
            if f:
                solo = len(self.playing) == 1
                f.cfg = {rid: self.cfg[rid] for rid in self.playing}
                f.roles = {rid: ("attack" if solo and f.roles.get(rid, "auto") == "auto" else f.roles.get(rid, "auto"))
                           for rid in self.playing}
                f.reposition(now)
            self.say(f"playing: {', '.join(self.playing)}")
            return {"ok": True, "playing": self.playing}
        if a == "touch":
            d = body.get("delta", 1)
            if d not in (1, -1) or isinstance(d, bool):
                return {"ok": False, "error": "delta must be 1 or -1"}
            if not f:
                return {"ok": False, "error": "no match running"}
            f.touches = max(0, f.touches + d)
            self.say(f"referee touch {'+1' if d > 0 else '-1'} -> {f.touches}", touches=f.touches)
            return {"ok": True, "touches": f.touches}
        if a in ("kickoff", "play_here", "restart"):
            # one match at a time: K / P used to replace a running match (score wiped, no question). Restart is the
            # only way to start over, and its op asks first (ops.match.restart).
            if a == "restart" and not f:
                return {"ok": False, "error": "no match running"}
            if a != "restart" and f:
                return {"ok": False, "error": "a match is running: Restart (asks first) or End match"}
            halted = [r for r in self.playing if self.halted(r)]
            if halted:
                return {"ok": False, "error": self.halt_reason(halted)}
            unready = [w for w in (self.not_ready(r) for r in self.playing) if w]
            if unready:           # a real robot not standing + linked would just stand there (or lie there)
                return {"ok": False, "error": "; ".join(unready)}
            fk_why = self.free_kick_refusal() if a != "restart" else None
            if fk_why:
                return {"ok": False, "error": fk_why}
            self._begin("match", None, flow=True, score0={"blue": 0, "red": 0}, playing=list(self.playing))
            self.score = {"blue": 0, "red": 0}
            self.ticker.clear()
            self.flow = MatchFlow([self.cfg[r] for r in self.playing], self.field, now, kickoff=a == "kickoff",
                                  restart_mode=self.params.get("restart_mode", "ball_rest"),
                                  free_kick=None if a == "restart" else self.params.get("free_kick", "off"),
                                  rng=self.flow_rng, params=self.params)
            fk = self.flow.fk
            if self.sim is not None:   # celebration: a goal must not teleport the robots back (sim kickoff reset)
                self.sim.keep_ball = self.params.get("celebrate_style", "none") != "none"
                if fk:                 # ...nor a free-kick goal; the match's own setting comes back at the kickoff
                    self.test["keep_ball0"], self.sim.keep_ball = self.sim.keep_ball, True
            if fk:
                self.ticker.add(None, fk["kicker"], f"Free kick{' (coin toss)' if fk['toss'] else ''}: "
                                f"{team_name(fk['kicker'])} kicks, {team_name(fk['goalie'])} in goal")
            else:
                self.ticker.add(None, None, "Kickoff: robots walk to their spots" if a == "kickoff" else "Play from here")
            return {"ok": True, "run": self.test["run_dir"]}
        if not f:
            return {"ok": False, "error": "no match running: press Kickoff"}
        if a in ("start_now", "kick"):    # start_now: kickoff / restart; kick: the free kick's KICK (its own action:
            fk_place = f.phase == "free_kick" and bool(f.fk) and f.fk["stage"] == "place"    # the leg swings at once)
            if fk_place != (a == "kick"):
                return {"ok": False, "error": "free kick: press KICK" if fk_place else
                        f"no free kick waiting for the ball (phase {f.phase})" if a == "kick" else
                        f"not waiting (phase {f.phase})"}
            ok = f.force_start(now)
            return {"ok": True, "phase": f.phase} if ok else {"ok": False, "error": f"not waiting (phase {f.phase})"}
        if a == "end_free_kick":       # operator: the free kick is over, straight to the kickoff
            if not f.end_free_kick(now):
                return {"ok": False, "error": f"no free kick running (phase {f.phase})"}
            self._reset_brains()
            self.say(f"free kick ended by the operator: kickoff, first ball {f.fb_due or 'nobody'}")
            return {"ok": True, "phase": f.phase}
        if a == "pause":              # strict: pausing twice is refused (resume is its own action)
            if f.pause(now, "Paused by the operator (P)"):
                # an ordinary stop: the paused zero ramps down (_decide). (Was a zero burst with the ramp memory kept:
                # 0.8 -> 0 -> 0.76 -> ramp down, a speed step each way.) Space is the instant stop.
                return {"ok": True, "phase": f.phase}
            return {"ok": False, "error": f"cannot pause in phase {f.phase}"}
        if a == "resume":
            out = {r: self.not_ready(r) or (f"{r.upper()} e-stopped" if r in self.estops else None)
                   for r in f.cfg}                            # the same list as P's label (ops._when_resume)
            out = {r: why for r, why in out.items() if why}
            if not f.resume(now):
                return {"ok": False, "error": "not paused"}
            for r in f.cfg:   # a link already down at this Resume is known to the operator (P's label names the
                self.link_lost_t.pop(r, None)   # robot): only a drop after it pauses the match again (_link_watch)
            if out:
                self.say("Resumed without " + "; ".join(out.values()))
            return {"ok": True, "phase": f.phase, "without": sorted(out)}
        if a == "reposition":
            if not f.reposition(now):
                return {"ok": False, "error": f"cannot reset in phase {f.phase}" + (": Resume first" if f.phase == "paused" else "")}
            return {"ok": True}
        if a == "job":
            rid, job = body.get("robot"), body.get("job")
            if rid not in f.cfg or job not in JOBS:
                return {"ok": False, "error": f"robot in {list(f.cfg)} and job in {JOBS}"}
            f.roles[rid] = job
            self.ticker.add(rid, self.cfg[rid].team, f"Operator: {rid.capitalize()} plays "
                            + {"auto": "either job (auto)", "attack": "attack", "defend": "goalie"}[job])
            return {"ok": True}
        if a != "end":                # an unknown action never ends a match
            return {"ok": False, "error": f"unknown match action {a!r}"}
        self._finish("ended", score=dict(f.score), touches=f.touches, goals=f.goals)
        return {"ok": True}

    @staticmethod
    def _num(body: dict, key: str, default: float, lo: float, hi: float) -> float:
        """body[key] as a float in [lo, hi] (missing, None or "" = default); anything else raises ValueError."""
        v = body.get(key, default)
        if v is None or v == "":
            v = default
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f"{key} must be a number in [{lo}, {hi}]")
        return float(v)

    def _match_running(self) -> dict:
        """The refusal for anything that would end a live match by replacing it (a test, free play, /action go) or
        change its settings under it (a preset load): only End match / Restart (both ask) or full time end a match.
        Dec 2 audit: free play, a test run or a preset load mid-match ended it as "replaced", unasked."""
        return {"ok": False, "error": "a match is running: End match first"}

    def _start_test(self, body: dict) -> dict:
        """Start one of TESTS: body {test, robot?, scenario? + per-test keys}. Refused during a match, for a one-robot
        test on an inactive or halted robot, and for bad arguments. The sim is put at the test's scenario first. A
        test already running is ended as "replaced" (_begin). Caller holds the lock."""
        if self.flow is not None:
            return self._match_running()
        name = body.get("test")
        if name not in TESTS:
            return {"ok": False, "error": f"unknown test {name!r}; one of {TESTS}"}
        active = [r.id for r in self.active]
        robot = body.get("robot") or active[0]
        if name in ONE_ROBOT_TESTS and robot not in active:
            return {"ok": False, "error": f"robot {robot!r} not active ({active})"}
        if name in ONE_ROBOT_TESTS and self.halted(robot):
            return {"ok": False, "error": f"{robot}: {self.halted(robot)} reported by the bridge; fix that first"
                                         " (IMU test / restart the stack; after a mux crash wait ~20 s)"}
        extra: dict = {}
        try:
            if name == "step":
                p = self.params
                asked = [self._num(body, k, 0.0, -CEIL[k], CEIL[k]) for k in ("vx", "vy", "wz")]
                cmd = [max(-p[k], min(p[k], v)) for v, k in zip(asked, ("max_vx", "max_vy", "max_wz"))]
                if not any(cmd):
                    return {"ok": False, "error": "step needs a non-zero vx, vy or wz (within max_*)"}
                extra = {"cmd": cmd, "cmd_asked": asked, "secs": self._num(body, "seconds", p["step_s"], 0.2, 10.0),
                         "obs": [], "sent": []}
            elif name == "deadman":
                extra = {"vx": self._num(body, "vx", self.params["deadman_vx"], 0.03, 0.2),
                         "mute_s": self._num(body, "mute_s", self.params["deadman_mute_s"], 0.5, 5.0),
                         "obs": [], "sent": []}
            elif name == "autoplay":
                extra = auto_args(body, self._num)
            elif name in ("goalie", "push_ball") and body.get("seconds") is not None:   # else the live test_timeout_s
                lo, hi = LIMITS["test_timeout_s"]
                extra = {"seconds": self._num(body, "seconds", self.params["test_timeout_s"], lo, hi)}
        except ValueError as e:
            return {"ok": False, "error": str(e)}
        if self.sim:
            scen = body.get("scenario") or SIM_SCENARIO.get(name)
            in_sim = set((truth_json(self.sim.truth()) or {}).get("robots", {}))
            if scen:
                self._reset_sim(scen, [robot] if name in ("push_ball", "goalie", "autoplay") else None)
            elif name in ("drive", "goto", "step", "deadman") and robot not in in_sim:
                self._reset_sim("kickoff")  # bring every robot back onto the field
        if name == "goto":
            tgt = body.get("target")
            if not (isinstance(tgt, list) and len(tgt) >= 2 and all(isinstance(v, (int, float)) for v in tgt[:2])):
                return {"ok": False, "error": "goto needs target [x, y] or [x, y, yaw]"}
            me = self.world.robots.get(robot) if self.world else None
            start = [me.pose.x, me.pose.y] if me else None
            self._begin("goto", robot, target=[float(v) for v in tgt[:3] if v is not None], start=start)
        elif name == "match":
            self._begin("match", None, score0=dict(self.score))
        elif name == "autoplay":
            self._begin("autoplay", robot, **extra)
            self.auto = AutoPlay(self.cfg[robot], self.field, time.monotonic(), **extra)
            self.auto_brain = Brain(self.cfg[robot], self.field)
            if self.sim is not None:
                self.sim.keep_ball = True     # a goal leaves the ball in the net (or bouncing back), no kickoff reset
        elif name == "sim_eval":
            self._begin("sim_eval", None)
            threading.Thread(target=self._sim_eval, args=(self.test, str(body.get("args", ""))), daemon=True).start()
        else:
            self._begin(name, robot, **extra)
        return {"ok": True, "run": self.test["run_dir"] if self.test else None}

    def warmup(self, loops: int = 0) -> dict:
        """show.warmup: start the warm-up for the playing robots, or (running) end it at the kickoff spots."""
        with self.lock:
            if self.test and self.test.get("name") == "warmup" and self.warm:
                self.warm.finish()
                self.say("warm-up: finishing, robots walk to their kickoff spots")
                return {"ok": True, "finishing": True}
            if self.flow:
                return {"ok": False, "error": "a match is running"}
            if self.test:
                return {"ok": False, "error": f"{self.test.get('name')} is running: Stop first"}
            halted = [r for r in self.playing if self.halted(r)]
            if halted:
                return {"ok": False, "error": f"{', '.join(halted)} halted ({self.halted(halted[0])})"}
            if self.sim is not None:
                in_sim = set((truth_json(self.sim.truth()) or {}).get("robots", {}))
                if not set(self.playing) <= in_sim:
                    self._reset_sim("kickoff")
            self._begin("warmup", None, loops=int(loops), playing=list(self.playing))
            self.last_match = None    # the scoreboard shows this show's 0-0, not the last match's score
            self.warm = Warmup([self.cfg[r] for r in self.playing], self.field, time.monotonic(), loops=int(loops))
            self.ticker.add(None, None, "Warm-up: robots stretch their legs at their kickoff spots")
            return {"ok": True, "run": self.test["run_dir"], "robots": list(self.playing)}

    SHOW_MODES = {"goalie": "Goalie", "offense": "Offense", "human": "Human vs Pupper", "pvp": "Pupper vs Pupper"}

    def mode_busy(self) -> str | None:
        """What a new Play mode would end ("Goalie", "a match", "warmup"...), None when idle. Caller holds the lock."""
        if self.flow is not None:
            return f"{self.SHOW_MODES.get((self.test or {}).get('show'), 'a match')} (match)"
        if self.test:
            return self.SHOW_MODES.get(self.test.get("show")) or str(self.test.get("name"))
        return None

    def start_mode(self, mode: str, robot: str | None = None, seconds: float | None = None,
                   replace: bool = False) -> dict:
        """op mode.start: one of the Play screen's demo modes, each an existing path:
          goalie   test goalie for `seconds` (saves / conceded / shots on Play),
          offense  autoplay with reset=none, after_roll=attack for `seconds`: attack and score, then wait for a person
                   to put the ball back in play and attack again (the robot never carries the ball back),
          human    a match with one robot (the human plays the other side), match_s = seconds,
          pvp      a match with both robots, match_s = seconds.
        Refused while something else runs unless replace=true (the UI asks first): it ends that run, then starts."""
        with self.lock:
            if mode not in self.SHOW_MODES:
                return {"ok": False, "error": f"mode must be one of {list(self.SHOW_MODES)}"}
            busy = self.mode_busy()
            if busy and not replace:
                return {"ok": False, "error": f"{busy} is running: end it first, or start with replace=true",
                        "busy": busy}
            active = [r.id for r in self.active]
            if mode == "pvp":
                if len(active) < 2:
                    return {"ok": False, "error": f"Pupper vs Pupper needs two active robots ({active})"}
                want = active
            else:
                rid = robot or (self.playing[0] if len(self.playing) == 1 else active[0] if active else None)
                if rid not in active:
                    return {"ok": False, "error": f"robot {rid!r} not active ({active})"}
                want = [rid]
            halted = [r for r in want if self.halted(r)]
            if halted:            # say so before ending what runs now
                return {"ok": False, "error": self.halt_reason(halted)}
            unready = [w for w in (self.not_ready(r) for r in want) if w]
            if unready:           # a real robot that is not standing and linked would just stand there
                return {"ok": False, "error": "; ".join(unready)}
            fk_why = self.free_kick_refusal(want) if mode in ("human", "pvp") else None
            if fk_why:            # before ending what runs now
                return {"ok": False, "error": fk_why}
            if mode in ("human", "pvp") and seconds is not None:
                lo, hi = LIMITS["match_s"]
                if not lo <= seconds <= hi:
                    return {"ok": False, "error": f"seconds must be in [{lo}, {hi}] for a match"}
            if busy:
                self.say(f"mode {mode}: ending {busy} first (operator confirmed)")
                if self.flow is not None:
                    self._play_action("end", {})      # final score kept (last_match)
                else:
                    self._finish("replaced")
                self._hard_stop("replaced")   # hard, with the ramp memory at zero: the new mode ramps up from standstill
            if mode == "goalie":
                res = self._start_test({"test": "goalie", "robot": want[0],
                                        **({"seconds": seconds} if seconds is not None else {})})
            elif mode == "offense":
                res = self._start_test({"test": "autoplay", "robot": want[0], "reset": "none", "after_roll": "attack",
                                        "minutes": (seconds if seconds is not None else 180.0) / 60.0})
            else:
                if seconds is not None and self.params.get("match_s") != float(seconds):
                    self._apply_params({**self.params, "match_s": float(seconds)})
                    self.say(f"params: match_s={float(seconds):g} (mode {mode})", params={"match_s": float(seconds)})
                res = self._play_action("variant", {"playing": want}) if self.playing != want else {"ok": True}
                if res.get("ok"):
                    res = self._play_action("kickoff", {})
            if res.get("ok") and self.test:
                self.test["show"] = mode
                if mode in ("goalie", "offense"):
                    self.ticker.clear()     # no left-over match lines under a solo run
                if self.run:
                    self.run.event({"ev": "show", "mode": mode, "seconds": seconds})
            return {**res, "mode": mode, "ended": busy}

    def _sim_eval(self, test: dict, args: str) -> None:
        """Thread of the sim_eval test: run `python -m fc.sim_eval <args>`, collect its output in test["output"] and
        <run>/sim_eval.txt, and end the test with its exit code. Stopping the test kills it at its next output line."""
        cmd = [sys.executable, "-m", "fc.sim_eval", *shlex.split(args)]
        test["output"] = f"$ {' '.join(cmd)}\n"
        try:
            p = subprocess.Popen(cmd, cwd=FINAL_PROJECT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            test["pid"] = p.pid
            for line in p.stdout:
                test["output"] += line
                if self.test is not test:  # stopped from the UI
                    p.kill()
                    break
            rc = p.wait()
        except OSError as e:
            test["output"] += f"failed: {e}\n"
            rc = -1
        Path(test["run_dir"], "sim_eval.txt").write_text(test["output"])
        with self.lock:
            if self.test is test:
                self._finish("ok" if rc == 0 else f"exit {rc}", returncode=rc, output_tail=test["output"][-4000:])

    # ---- stops ---------------------------------------------------------------------------------------
    # STOP (Space, stop()): zero speed now, legs stay on, nothing latches; a match pauses, any other run ends.
    # E-STOP (Esc, estop()): legs off on the robot and a latch here (self.estops) until a Home / Ready / Get up
    # re-arms it. It travels three ways: the signed UDP burst plus a resend every tick (_estop_pending); fcctl estop
    # over ssh when the bridge does not ack or a stand-up op is in flight (_estop_ssh_plan); and the loop's backstop
    # for a press no ack confirmed (_estop_escalate).
    def stop(self) -> dict:
        """Immediate: zero bursts first, then bookkeeping. A running match pauses instead of ending (every
        robot holds zero in the paused phase, the score is kept; End match ends it); anything else ends."""
        if self.link:
            self.link.stop_all()
        with self.lock:
            self._kick_abort_now()
            self.teleop.clear()
            self.prev.clear()
            if self._pause_match("STOP (Space)"):
                return {"ok": True, "paused": True}
            if self.test:
                self._finish("stopped")
            self.mode = "idle"
        return {"ok": True}

    def _pause_end_words(self) -> str:
        """pause_end_s in words ("3 min"), for messages."""
        return _dur(self.params.get("pause_end_s", FLOW_DEFAULTS["pause_end_s"]))

    def _pause_match(self, why: str) -> bool:
        """A running show-flow match pauses (every robot holds zero, the score is kept; Resume = countdown, End
        match ends it). True if a match is (now) paused. Caller holds the lock."""
        f = self.flow
        if f is None or self.mode != "match" or not (self.test or {}).get("flow") or f.phase == "full_time":
            return False
        if f.phase != "paused":
            f.pause(time.monotonic(), why)
            self.say(f"{why}: match paused at {f.score['blue']}-{f.score['red']} (Get up the robots on their cards, then"
                     f" Resume; or End; ends by itself after {self._pause_end_words()} paused)")
        elif why.startswith("E-STOP") or (why.endswith(" DOWN") and not f.pause_why.startswith("E-STOP")):
            f.pause_why = why          # a robot down while already paused: the prompt says so
        return True

    def estop(self, robot: str | None = None, fell: bool = False) -> dict:
        """E-STOP (SPEC v1.1): signed e-stop burst first, then bookkeeping. robot None/"all" = every
        active robot; an unknown id also e-stops everyone (fail safe). The robot latches with its legs
        off (damped drop); the app holds zero for it until a successful Ready re-arms it. fell: Mark fallen (the
        operator saw a fall the robot did not report): the same latch, the card says FELL."""
        active = [r.id for r in self.active]
        targets = [robot] if robot in active else active
        t_press = time.monotonic()   # before the burst: acks to its first packets confirm it
        # First e-stop packet now; the latch below (zero commands, an e-stop packet every tick until acked) comes
        # next; the rest of the SPEC burst (4 more, 20 ms apart) goes out on a side thread, so the press is answered
        # in ms, not after the 80 ms burst (owner Dec 1: "E-STOP doesn't respond as fast as I want").
        link = self.link
        sent = link.estop(targets, burst=1) if link else []
        if link:
            n, gap = LINK_ESTOP_BURST
            threading.Thread(target=lambda: (time.sleep(gap), link.estop(targets, burst=n - 1, gap_s=gap)),
                             daemon=True, name="fc-estop-burst").start()
        with self.lock:
            self._kick_abort_now(targets, send=False)   # the bridge's own R3 ends a kick; the loop sends aborts after
            whole = len(targets) == len(active)
            # E-STOP all during a match pauses it like Space (score kept, operator Nov 28); the robots stay latched
            # until Get up / Ready, then Resume. Any other test ends.
            if self.test and (whole or self.test.get("robot") in targets) and not (whole and self._pause_match(
                    "E-STOP: " + ", ".join(t.upper() for t in targets))):
                self._finish("estop", estop=targets)
            if whole:
                self.teleop.clear()
            for rid in targets:
                self.prev.pop(rid, None)
                self.rejoin.pop(rid, None)
                reason = "sim: emulated latch" if self.sim is not None else "" if self.link else "link off: nothing sent"
                if rid in self.estops:
                    # an older latch never absorbs the press: a robot latch is cleared by robot evidence (a status
                    # saying stack off / standing unlatched), and a Get up / Ready running now would clear it on
                    # success. The press becomes a fresh operator latch at t_press (resent until the robot confirms
                    # it); only a Home / Ready / Get up started after it ends it (review of cba8d70, Nov 30).
                    old = self.estops.pop(rid)
                    reason = ("pressed during " + str(self.ops[rid].get("op")) if self._rearming(rid, t_press)
                              else f"pressed (was {old.get('by')}: {old.get('reason') or 'latched'})")
                if fell:
                    reason = "fell (marked by the operator)" + (f"; {reason}" if reason else "")
                self._latch(rid, "operator", confirmed=self.sim is not None, reason=reason, t=t_press)
            ssh = self._estop_ssh_plan(targets) if self.sim is None and not self.dry_run_ops else []
        via = self._estop_ssh_fire(ssh, t_press) if ssh else []
        return {"ok": True, "robots": targets, "sent": sent, "ssh": via}

    def _estop_ssh_plan(self, targets: list[str], late: str = "") -> list[tuple[str, str, dict | None]]:
        """Robots whose E-STOP must also go over ssh (fcctl estop), as (rid, why, op to cancel): no bridge acks (the
        bridge starts only at the end of Ready, Dec 2 red: ~15 presses did nothing) or a Home / Ready / Get up /
        start in flight (it would stand the robot after the press). late (_estop_escalate): every target, with this
        reason when neither holds. Caller holds the lock."""
        plan = []
        for rid in targets:
            r = self.cfg.get(rid)
            if r is None or not r.host or not HOST_RE.fullmatch(r.host) or r.host.startswith("-"):
                continue
            op = self.ops.get(rid) or {}
            inflight = op if op.get("running") and op.get("op") in ESTOP_SSH_OPS else None
            linked = self.link is not None and bool((self._lstat.get(rid) or {}).get("connected"))
            if inflight is not None or not linked or late:
                why = "bridge not up" if not linked else f"{self._op_name(inflight)} in flight" if inflight else late
                plan.append((rid, why, inflight))
        return plan

    def _estop_escalate(self, now: float) -> None:
        """The loop's E-STOP backstop: an operator press also goes over ssh (fcctl estop, once per press) when no ack
        confirmed it within ESTOP_SSH_AFTER_S and the press sent none (a bridge that died < CONNECTED_AGE_S before
        the press still looked linked: a burst, ESTOP_RESEND_S of resends, then nothing), or when its own fcctl estop
        had to wait for an earlier press's (_estop_ssh_fire). Never for a press the operator has since confirmed a
        Home / Ready / Get up over (that op re-arms it). Only adds a stop path. Caller holds the lock."""
        if self.sim is not None or self.dry_run_ops:
            return
        for rid, e in list(self.estops.items()):
            cur, op = self._estop_ssh.get(rid) or {}, self.ops.get(rid) or {}
            if (e["by"] != "operator" or cur.get("running") or cur.get("t") == e["t"]
                    or (op.get("op") in ESTOP_SSH_OPS and op.get("t_confirm", -math.inf) > e["t"])):
                continue
            if e.get("ssh_due") or (not e["confirmed"] and now - e["t"] >= ESTOP_SSH_AFTER_S):
                plan = self._estop_ssh_plan([rid], late=e.get("ssh_due") or "not confirmed by the bridge")
                self._estop_ssh_fire(plan, e["t"])

    def _op_name(self, op: dict | None) -> str:
        """The op's name for messages; a Ready that homes is "home"."""
        o = (op or {}).get("op")
        return "home" if o == "ready" and (op or {}).get("home") else str(o)

    def _estop_ssh_fire(self, plan: list[tuple[str, str, dict | None]], t_press: float) -> list[str]:
        """Cancel each in-flight op (kill its local ssh: fast, the stream then ends as failed) and run fcctl estop on
        the Pi on a side thread: it latches there, kills the remote ready/getup (killing ssh alone does not reliably
        stop it), and switches the legs off (via the bridge if one runs) or stops a homing stack. The press itself
        stays a ms-fast call."""
        fired = []
        for rid, why, op in plan:
            cancelled = ""
            if op is not None:
                op["cancelled"] = "E-STOP"
                p = self._op_procs.get(rid)
                if p is not None:
                    try:
                        p.kill()
                    except (OSError, AttributeError):
                        pass
                cancelled = f", {self._op_name(op)} cancelled"
            with self.lock:   # (one fcctl estop per robot at a time: the press and the loop both come here)
                cur, e = self._estop_ssh.get(rid), self.estops.get(rid)
                busy = cur is not None and bool(cur.get("running"))
                if not busy:
                    self._estop_ssh[rid] = {"running": True, "t": t_press, "why": why, "msg": None}
                if e is not None and e["t"] == t_press:
                    e["ssh_sending"] = True
                    if busy:   # the running one was sent for an earlier press: this press gets its own when that
                        e["ssh_due"] = why   # one ends (_estop_escalate), and only its own result confirms it
            if busy:
                self.say(f"E-STOP {rid}: {why}{cancelled}; fcctl estop over ssh already running, this press follows it",
                         robot=rid)
                continue
            self.say(f"E-STOP {rid}: {why}, sending fcctl estop over ssh{cancelled}", robot=rid)
            threading.Thread(target=self._estop_ssh_run, args=(rid, why, cancelled, t_press), daemon=True,
                             name=f"fc-estop-ssh-{rid}").start()
            fired.append(rid)
        return fired

    def _estop_ssh_run(self, rid: str, why: str, cancelled: str, t_press: float) -> None:
        """Thread: fcctl estop over ssh for the press at t_press (up to ESTOP_SSH_TIMEOUT_S). An ok reply confirms that
        press's latch (and legs off, when the reply says so); a failure tells the operator to press again. Then a
        status refresh, unless an op runs on the robot."""
        state = self._estop_ssh[rid]
        res, rc = None, None
        try:
            cmd = self._ssh_via(rid, ["ssh", *SSH_OPTS, "--", self.cfg[rid].host, "bash ~/fc-v1/robot/fcctl.sh estop"])
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=ESTOP_SSH_TIMEOUT_S, cwd=FINAL_PROJECT)
            rc = p.returncode
            for line in reversed(p.stdout.strip().splitlines()):
                try:
                    obj = json.loads(line)
                except ValueError:
                    continue
                if isinstance(obj, dict):
                    res = obj
                    break
        except subprocess.TimeoutExpired:
            rc = "timeout"
        except OSError as e:
            rc = f"error {e}"
        ok = bool(res and res.get("ok") is True)
        legs = str((res or {}).get("legs") or "")
        msg = (str(res.get("msg") or "") if res else f"no answer (rc {rc})")
        with self.lock:
            state.update(running=False, ok=ok, msg=msg, rc=rc, t_end=time.monotonic())
            e = self.estops.get(rid)
            if e is not None and e["t"] == t_press:   # the latch of this press only (a later press gets its own ssh)
                e["ssh"], e["ssh_sending"] = {"ok": ok, "msg": msg}, False
                if ok:
                    e["confirmed"] = True
                    if legs.startswith(("off", "limp")):
                        e["legs_off"] = True
            if ok:
                self.say(f"E-STOP {rid}: {why}, sent over ssh: {legs or 'no stack'}{cancelled} ({msg})", robot=rid, ssh=res)
            else:
                self.say(f"E-STOP {rid} over ssh NOT CONFIRMED ({msg}): press E-STOP again; else lift and tilt it, or "
                         "its power switch", robot=rid, ssh=res)
        if not (self.ops.get(rid) or {}).get("running"):
            self._refresh_status(rid)       # the card shows the robot's state after the stop

    def _estop_clear_sim(self, robot) -> dict:
        """Sim only: stands in for the Ready that re-arms a real robot. Caller holds the lock."""
        if self.sim is None:
            return {"ok": False, "error": "a real robot is re-armed only by Ready (fcctl ready --confirm)"}
        ids = [robot] if robot in self.estops else list(self.estops) if robot in (None, "", "all") else []
        for rid in ids:
            self.estops.pop(rid, None)
            self.estop_cleared[rid] = time.monotonic()
        self.say(f"sim: e-stop cleared for {', '.join(ids) or 'nobody'}")
        for rid in ids:
            self._rejoin_hold(rid)
        return {"ok": True, "cleared": ids}

    # ---- params and presets ----------------------------------------------------------------------------
    def _apply_params(self, new: dict) -> None:
        """Replace every value in place: Link and Eye hold this same dict."""
        self.params.clear()
        self.params.update(new)
        if self.sim is not None:
            self.sim.set_params(self.params)  # the sim copies its params

    def set_params(self, changes: dict) -> dict:
        """POST /params, op params.set: apply the valid subset live (validate_params) and report the rest; ok only
        when nothing was rejected. Not saved: params.json and presets are the files."""
        with self.lock:
            ok, errors = validate_params(self.params, changes)
            if ok:
                self._apply_params({**self.params, **ok})
                self.say("params: " + ", ".join(f"{k}={v}" for k, v in ok.items()), params=ok)
        return {"ok": not errors, "applied": ok, "errors": errors}

    def preset(self, body: dict) -> dict:
        """op load: base params + the preset's keys (presets never stack). op save: only the keys that differ
        from base (plus the preset's robot profile). op base: back to base params.
        Keys starting with "_" are metadata: _profile (robot profile for start), _note, _stack."""
        op = body.get("op")
        if op in ("load", "base"):
            with self.lock:
                if self.flow is not None:      # a load rebuilds from base params: it reset a tile's match_s mid-match
                    return self._match_running()
        if op == "base":
            with self.lock:
                self._apply_params(dict(self.base_params))
                self.preset_name, self.preset_vals, self.preset_profile, self.preset_note = None, {}, None, ""
                self.preset_stack = {}
                self.say("params reset to base (params.json + defaults)")
            return {"ok": True}
        name = str(body.get("name", ""))
        if not PRESET_NAME_RE.fullmatch(name):
            return {"ok": False, "error": "preset name: letters, digits, - and _ only"}
        path = self.presets_dir / f"{name}.json"
        if op == "save":
            with self.lock:
                diff = {k: v for k, v in sorted(self.params.items()) if self.base_params.get(k) != v}
                if self.preset_stack:
                    diff = {"_stack": dict(self.preset_stack), **diff}
                if self.preset_profile:
                    diff = {"_profile": self.preset_profile, **diff}
                self.presets_dir.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(diff, indent=1) + "\n")
                self.preset_name, self.preset_vals = name, {k: v for k, v in diff.items() if not k.startswith("_")}
                self.say(f"preset saved: {name} ({len(self.preset_vals)} keys differ from base)")
            return {"ok": True, "keys": sorted(diff)}
        if op == "load":
            if not path.exists():
                return {"ok": False, "error": f"no preset {name}"}
            try:
                data = json.loads(path.read_text())
                if not isinstance(data, dict):
                    raise ValueError("not a JSON object")
            except ValueError as e:
                return {"ok": False, "error": f"preset {name}: {e}"}
            vals = {k: v for k, v in data.items() if not k.startswith("_")}
            with self.lock:
                ok, errors = validate_params(self.base_params, vals)
                prof = data.get("_profile")
                known = self.profiles()
                if prof is not None and prof not in known:
                    errors.append(f"_profile {prof!r} is not one of {known} (start will refuse it)")
                stack, serr = validate_stack(data.get("_stack"))
                errors += serr
                if isinstance(prof, str) and prof.endswith("_hh0") and stack.get("heading_hold") == "on":
                    errors.append(f"_profile {prof} turns heading hold off but _stack says on: use the base profile")
                self._apply_params({**self.base_params, **ok})
                self.preset_name, self.preset_vals = name, ok
                self.preset_profile = prof if isinstance(prof, str) else None
                self.preset_stack = stack
                self.preset_note = str(data.get("_note", ""))
                self.say(f"preset loaded: {name} ({len(ok)} keys"
                         + (f", profile {self.preset_profile}" if self.preset_profile else "")
                         + (f", stack {' '.join(stack_args(stack))}" if stack else "")
                         + (f"; {len(errors)} rejected: {'; '.join(errors)}" if errors else "") + ")",
                         preset=name, params=ok)
            return {"ok": True, "applied": len(ok), "errors": errors, "stack": stack}
        return {"ok": False, "error": "op must be save, load or base"}

    # ---- robot ops over ssh ----------------------------------------------------------
    def _set_phase(self, rid: str, phase: str | None) -> None:
        """Record an fcctl phase with its time (None = unknown: changed on the Pi). Either way robot_phase_set_t
        marks the change, so a status asked before it never lands as evidence (_take_status)."""
        self.robot_phase_set_t[rid] = time.monotonic()
        if phase is None:
            self.robot_phase.pop(rid, None)
            self.robot_phase_t.pop(rid, None)
        else:
            self.robot_phase[rid], self.robot_phase_t[rid] = phase, time.monotonic()

    def phase_age(self, rid: str, now: float | None = None) -> float | None:
        """Seconds since the robot's fcctl phase was reported; None while it is unknown."""
        t = self.robot_phase_t.get(rid)
        return None if t is None or rid not in self.robot_phase else (time.monotonic() if now is None else now) - t

    @staticmethod
    def profiles() -> list[str]:
        """Robot profile names (fc/robot/profiles/*.sh)."""
        return sorted(p.stem for p in PROFILES_DIR.glob("*.sh"))

    def robot_op(self, body: dict) -> dict:
        """Start one robot op: body {robot, op in ROBOT_OPS, + per-op keys}. Runs `fcctl.sh <args>` on the Pi over ssh
        (stage: the local stage.sh; --dry-run-ops: a pretend robot) on a worker thread and replies at once with
        {ok, cmd, seq}; progress and the result land in self.ops[robot] (/state "ops").
        Refused: an op already running on that robot (stop and down are always let through); start / ready / getup
        without confirm=true, with an E-STOP latched after the operator's confirm, or while an fcctl estop to that
        robot is still on its way. The host comes from robots.json only; every remote argument is allowlisted and
        shell-quoted."""
        rid, op = body.get("robot"), body.get("op")
        r = self.cfg.get(rid)
        if r is None or op not in ROBOT_OPS:
            return {"ok": False, "error": f"need robot in {list(self.cfg)} and op in {ROBOT_OPS}"}
        if not r.host:
            return {"ok": False, "error": f"{rid} has no host in robots.json"}
        if op in CONFIRM_OPS and body.get("confirm") is not True:
            return {"ok": False, "error": f"{op} " + ("stands the robot up" if op == "getup" else "homes the legs")
                    + ": send confirm=true"}
        # The operator's intent time is when they pressed Yes, not when the op starts: the UI may wait 1-70 s for a
        # fresh fcctl status after Yes. seen_t = the server's state time "t" of the screen they confirmed on. A latch
        # set after it (E-STOP, R3, the robot's own cutoff) was not part of what they confirmed: refuse, and the
        # latch-clear rule at the end of the op compares against this point too. No seen_t (fc.ctl, legacy /robot):
        # the request itself is the confirm point.
        t_confirm = time.monotonic()
        if op in CONFIRM_OPS:
            seen = body.get("seen_t")
            if seen is not None:
                if isinstance(seen, bool) or not isinstance(seen, (int, float)) or not math.isfinite(seen):
                    return {"ok": False, "error": "seen_t must be the server state time t the operator confirmed on"}
                t_confirm = min(float(seen), t_confirm)
            with self.lock:
                e = self.estops.get(rid)
            if e is not None and e["t"] > t_confirm:
                return {"ok": False, "error": f"E-STOP on {rid.upper()} pressed after you confirmed ({e['by']}"
                        + (f": {e['reason']}" if e.get("reason") else "") + "): nothing moved. Check it, then press again"}
        cur = self.ops.get(rid)
        if cur and cur.get("running") and op not in ALWAYS_OPS:   # stop/down are never refused here
            return {"ok": False, "error": f"{cur['op']} still running on {rid}"}
        with self.lock:
            stopping = bool((self._estop_ssh.get(rid) or {}).get("running"))
        if stopping and op in ESTOP_SSH_OPS:
            # an fcctl estop still on its way (a slow or fallback ssh) would land on this op's robot seconds later and
            # drop it mid-stand: its result decides nothing about ordering, so the stand waits for it (Dec 3 review)
            return {"ok": False, "error": f"E-STOP to {rid.upper()} is still on its way over ssh: nothing moved. "
                    "Wait for its result on the card, then press again"}
        host = r.host  # only ever from robots.json, never from the request
        if not HOST_RE.fullmatch(host) or host.startswith("-"):
            return {"ok": False, "error": f"{rid}: bad host {host!r} in robots.json"}
        timeout = OP_TIMEOUT_S.get(op, 60)
        # ssh joins remote args into one string for the Pi's shell, so every argument is
        # allowlisted here and shlex-quoted below.
        if op in ("start", "ready"):
            profile = body.get("profile") or self.preset_profile or r.profile
            known = self.profiles()
            if profile not in known:
                return {"ok": False, "error": f"unknown profile {profile!r}; one of {known}"}
            raw = dict(self.preset_stack)
            if body.get("back_cap") is not None:   # ctl ready --back-cap: this start only (walker-backward.md ladder)
                raw["back_cap"] = body["back_cap"]
            stack, serr = validate_stack(raw)
            if serr:
                return {"ok": False, "error": "; ".join(serr)}
            # The operator confirmed in the UI: ready homes (stack not running) or stands (homed), and
            # re-arms a latched e-stop; fcctl needs --confirm for each. Stack options come last.
            # Only an explicit Home (home=true) may start the stack: every other ready sends --no-home, so a stack
            # that died after the status check is refused on the Pi instead of homing on the floor.
            home = op == "start" or body.get("home") is True
            if home and self.params.get("free_kick", "off") != "off" and "kick" not in stack:
                # a free kick needs the kick controller, loaded at stack start. A Ready of a running stack keeps
                # its stack (fcctl refuses a different --kick); the Start guard names a missing kick controller.
                stack["kick"] = "on"
            args = [op, profile, "--confirm", *([] if home else ["--no-home"]), *stack_args(stack)]
            pov = body.get("pov")
            if pov is not None and not isinstance(pov, bool):
                return {"ok": False, "error": "pov must be true or false"}
        elif op == "imu_test":
            secs = body.get("seconds", 5)
            lo, hi = IMU_TEST_S
            if isinstance(secs, bool) or not isinstance(secs, int) or not lo <= secs <= hi:
                return {"ok": False, "error": f"seconds must be an integer in [{lo}, {hi}]"}
            args = ["imu-test", str(secs)]
            mode, cond = body.get("mode"), body.get("condition")
            if mode is not None:
                if mode not in IMU_MODES:
                    return {"ok": False, "error": f"mode must be one of {IMU_MODES}"}
                args += ["--mode", mode]
            if cond is not None:
                if not isinstance(cond, str) or not IMU_CONDITION_RE.fullmatch(cond):
                    return {"ok": False, "error": "condition: 1-24 of a-z, 0-9, _"}
                args += ["--condition", cond]
            timeout = secs + 90
        else:
            # down/stop never get --force here: a robot not confirmed lying stays up (use R3).
            # down keep_stack=true: lie down, keep the stack homed (next Ready needs no stand).
            args = {"status": ["status"], "battery": ["battery"], "stop": ["stop"], "getup": ["getup"],
                    "down": ["down", "--keep-stack"] if body.get("keep_stack") is True else ["down"],
                    "bridge_start": ["bridge", "start", "--robot-id", rid],
                    "bridge_stop": ["bridge", "stop"], "stage": []}[op]
        if op == "stage":
            cmd = ["bash", str(HERE / "robot" / "stage.sh"), host]  # local script, no shell
        else:
            remote = "bash ~/fc-v1/robot/fcctl.sh " + " ".join(shlex.quote(a) for a in args)
            cmd = ["ssh", *SSH_OPTS, "--", host, remote]
        if self.dry_run_ops:
            cmd = ["echo", "DRY-RUN:", *cmd]
        shown = " ".join(cmd)
        if self.dry_run_ops:      # a pretend robot, so the Home -> Ready flow can be rehearsed without one
            cmd = self._dry_robot(rid, op, shown, keep=body.get("keep_stack") is True, home=body.get("home"))
        self._op_seq += 1     # lets a client tell this op's result from an older one
        state = {"op": op, "cmd": shown, "running": True, "rc": None, "out": "", "t": time.strftime("%H:%M:%S"),
                 "timeout_s": timeout, "t0": time.monotonic(), "seq": self._op_seq, "keep_stack": body.get("keep_stack") is True,
                 "t_confirm": t_confirm}
        if op in ("ready", "start"):
            state["home"] = home       # Home (homes on the stand) or Ready: the card names the failed step by it
        if op == "ready":   # POV feed after a successful Ready: default on when robots.json has a cam_url
            pov = body.get("pov")
            state["pov"] = bool(r.cam_url) if pov is None else pov
        self.ops[rid] = state
        self.say(f"robot {rid}: {op}" + (" (dry run)" if self.dry_run_ops else ""), cmd=state["cmd"])
        target = self._run_stream if op in ("ready", "getup", "down") else self._run_op
        reading = self._batt_reading.get(rid) if op in ("start", *REARM_OPS) else None
        if reading is not None and not reading.is_set():
            # A background battery read (ADC on the IMU's I2C bus) is in flight on this robot: let it finish before the
            # walker starts. Bounded: past BATTERY_WAIT_S the op goes anyway. An overlap is no hazard (a read only
            # shares the bus); the wait keeps the two apart in the common case and never holds the op for long.
            def target(rid, state, cmd, timeout, go=target, reading=reading):
                reading.wait(BATTERY_WAIT_S)
                go(rid, state, cmd, timeout)
        threading.Thread(target=target, args=(rid, state, cmd, timeout), daemon=True).start()
        return {"ok": True, "cmd": state["cmd"], "seq": state["seq"]}

    DRY_STEP_S = 1.0      # pretend robot: seconds per progress line (homing really takes ~25-40 s)

    def _dry_robot(self, rid: str, op: str, shown: str, keep: bool = False, home=None) -> list[str]:
        """--dry-run-ops: a command that prints the DRY-RUN line, then fcctl-like JSON as a pretend robot would:
        status reports a pretend phase (starts "off"), ready homes (off) or stands and links (homed / standing),
        getup / down / stop move it on. Lets Home -> Ready -> Get up -> Lie down be rehearsed in the browser."""
        ph, d, rc = self._dry_phase.get(rid, "off"), self.DRY_STEP_S, 0
        lines: list = []
        if op == "status":
            lines = [[0.2, {"phase": ph, "light": "dry run", "phase_detail": "pretend robot (--dry-run-ops)"}]]
        elif op == "battery":
            lines = [[0.3, {"ok": True, "battery": {"pct": 81, "volts": 16.31}, "wall_power": False, "pretend": True}]]
        elif op == "ready" and ph == "off" and home is not True:   # --no-home, like fcctl: never homes
            lines = [[0.3, {"phase": "error", "ok": False, "action": "refused", "at": "not_homed",
                            "msg": "not homed (stack not running): put it on the stand and press Home (pretend)",
                            "done": True}]]
            rc = 7
        elif op in ("ready", "start") and ph == "off":
            lines = [[d, {"phase": "starting", "ok": True, "msg": "homing (pretend)"}],
                     [d, {"phase": "homed", "ok": True, "msg": "homed. Move the robot to the floor (pretend)", "done": True}]]
            ph = "homed"
        elif op == "getup" and ph == "off":
            lines = [[0.3, {"ok": False, "msg": "stack not running: Home it on the stand (pretend)",
                            "done": True}]]
            rc = 1
        elif op in ("ready", "getup"):
            lines = [[d, {"phase": "standing", "ok": True, "msg": "standing (pretend)"}],
                     [d, {"phase": "ready", "ok": True, "msg": "linked (pretend)", "done": True}]]
            ph = "ready"
        elif op == "down":
            lines = [[d, {"phase": "lowering", "ok": True, "msg": "lowering (pretend)"}],
                     [d / 2, {"phase": "down", "ok": True, "msg": "lying down" + (", stack kept" if keep else ""), "done": True}]]
            ph = "homed" if keep else "off"
        elif op == "stop":
            ph = "off"
        self._dry_phase[rid] = ph
        script = ("import json, sys, time\nprint(sys.argv[2], flush=True)\n"
                  "for d, o in json.loads(sys.argv[1]):\n    time.sleep(d)\n    print(json.dumps(o), flush=True)\n"
                  "sys.exit(int(sys.argv[3]))\n")
        return [sys.executable, "-c", script, json.dumps(lines), shown, str(rc)]

    def _ssh_via(self, rid: str, cmd: list[str], state: dict | None = None) -> list[str]:
        """An ssh command to the robots.json host, or, when that does not answer within SSH_PROBE_S, to the robot's
        mDNS name (venues.json) or its venue-resolved control address (pi@...). Other commands pass unchanged."""
        if cmd[:1] != ["ssh"] or "--" not in cmd:
            return cmd
        i = cmd.index("--") + 1
        alts = [f"pi@{a}" for a in (self.mdns.get(rid), self.udp_hosts.get(rid)) if a]
        cands = [h for h in dict.fromkeys([cmd[i], *alts]) if HOST_RE.fullmatch(h) and not h.startswith("-")]
        host = pick_ssh_host(cands, probe=self.ssh_probe)
        if host == cmd[i]:
            return cmd
        self.say(f"robot {rid}: {cmd[i]} not answering; ssh via {host}")
        cmd = [*cmd[:i], host, *cmd[i + 1:]]
        if state is not None:
            state["cmd"] = " ".join(cmd)
        return cmd

    def _run_stream(self, rid: str, state: dict, cmd: list[str], timeout: float) -> None:
        """Long op whose output is JSON progress lines (fcctl ready: phase, elapsed, ok, error):
        each line shows as it arrives; the newest JSON object is state["progress"]."""
        state["progress"] = {}
        cmd = self._ssh_via(rid, cmd, state)
        if state.get("cancelled"):     # E-STOP pressed before the ssh even started
            state.update(rc=-1, running=False, t_end=time.monotonic(),
                         progress={"ok": False, "error": f"cancelled by {state['cancelled']} before it started"})
            self.say(f"robot {rid}: {state['op']} cancelled by {state['cancelled']}")
            return
        try:
            p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                                 cwd=FINAL_PROJECT)
        except OSError as e:
            state.update(out=str(e), rc=-1, running=False, progress={"ok": False, "error": str(e)})
            self.say(f"robot {rid}: {state['op']} -> {e}")
            return
        self._op_procs[rid] = p
        if state.get("cancelled"):     # E-STOP landed between the check and the Popen
            try:
                p.kill()
            except (OSError, AttributeError):
                pass
        try:
            self._stream_body(rid, state, p, timeout)
        except Exception as e:  # noqa: BLE001 - a bad line / reader error must not leave the op "running" forever
            try:
                p.kill()
            except OSError:
                pass
            err = f"op reader error: {type(e).__name__}: {e}"
            state.update(rc=-1 if state.get("rc") in (None, 0) else state["rc"],
                         progress={**(state.get("progress") or {}), "ok": False, "error": err})
            self.say(f"robot {rid}: {state['op']} -> {err}")
        finally:
            if self._op_procs.get(rid) is p:
                self._op_procs.pop(rid, None)
            state.setdefault("t_end", time.monotonic())
            state["running"] = False

    def _stream_body(self, rid: str, state: dict, p, timeout: float) -> None:
        """Read the op's JSON progress lines until it exits (killed at `timeout`), then settle the result: the robot's
        phase, the e-stop latch (cleared only by a clean Ready / Get up / Home, and only a latch from before the
        operator's confirm), the POV feed, a status refresh. A failed or cancelled Ready / Get up leaves the phase
        unknown and asks the robot for its status."""
        timed_out = []
        timer = threading.Timer(timeout, lambda: (timed_out.append(1), p.kill()))
        timer.start()
        try:
            for line in p.stdout:
                state["out"] = (state["out"] + line)[-4000:]
                try:
                    obj = json.loads(line)
                except ValueError:
                    continue
                if isinstance(obj, dict):
                    if obj.get("ok") is False and obj.get("msg") and not obj.get("error"):
                        obj = {**obj, "error": obj["msg"]}   # fcctl puts the reason in msg
                    state["progress"] = obj
                    # only fcctl's status phases: its progress words (begin, standing_up, bridge, error...) are not a
                    # robot state, and a fresh unknown phase reads as a robot fault ("stop the stack")
                    if state["op"] in REARM_OPS and obj.get("phase") in STREAM_PHASES:
                        self._set_phase(rid, obj["phase"])
            state["rc"] = p.wait()
        finally:
            timer.cancel()
        if state.get("cancelled"):
            state["progress"] = {**state["progress"], "ok": False,
                                 "error": f"cancelled by {state['cancelled']} (fcctl estop stops it on the Pi)"}
            if state["rc"] == 0:
                state["rc"] = -1      # finished as the press landed: still not a success that may clear a latch
        elif timed_out:
            state["progress"] = {**state["progress"], "ok": False, "error": f"timeout after {timeout:.0f} s"}
        elif state["rc"] != 0 and not state["progress"].get("error"):
            state["progress"] = {**state["progress"], "ok": False, "error": f"exit {state['rc']}"}
        state["t_end"] = time.monotonic()
        state["running"] = False
        self.say(f"robot {rid}: {state['op']} -> rc {state['rc']}", out=state["out"][-1500:])
        prog = state["progress"]
        ok = state["rc"] == 0 and not timed_out
        if state["op"] == "down":
            if ok:   # down --keep-stack: lying down, stack kept homed (fcctl "stack":"kept"): Ready stands it again
                self._set_phase(rid, "homed" if state.get("keep_stack") else "off")
            elif down_failed(state):
                self.say(f"robot {rid}: DOWN REFUSED - still standing? hold the robot, then E-STOP (Esc) ({prog.get('error')})")
            return
        if not ok:   # refused / failed / timed out / ssh dropped part-way: where the robot is now is unknown, so ask
            # it (e.g. Get up refused by the tilt gate: still homed and e-stopped, Get up again; not a fault)
            self._set_phase(rid, self._dry_phase.get(rid) if self.dry_run_ops else None)   # pretend robot: its phase
            if not self.dry_run_ops:
                self._refresh_status(rid)
            return
        armed = ok and prog.get("phase") == "ready" and prog.get("ok") is True   # the dry-run pretend robot says so too
        # Home (ready from stack off, homes on the stand) is a confirmed ready --confirm: the Pi clears its latch
        # (run/estop.json) before homing, so the app's latch from before the op ends too. Next step: Ready.
        # Only a latch from before the operator's Yes (t_confirm <= t0) ends: one set after it was never confirmed.
        homed = (ok and state["op"] == "ready" and prog.get("phase") == "homed" and prog.get("ok") is True
                 and prog.get("done") is True)
        if armed or homed:
            with self.lock:
                e = self.estops.get(rid)
                if e is not None and e["t"] < state.get("t_confirm", state["t0"]):
                    self.estops.pop(rid)
                    self.estop_cleared[rid] = time.monotonic()
                    self.say(f"E-STOP on {rid} cleared: {'Home' if homed else self._op_word(state['op'])} re-armed it", robot=rid)
                    self._rejoin_hold(rid)
                elif e is not None:
                    self.say(f"E-STOP on {rid} was pressed during {self._op_word(state['op'])}: still latched, "
                             f"press {self._op_word(state['op'])} again", robot=rid)
        if armed:
            if state.get("pov"):
                self._pov_start(rid)
            if not self.dry_run_ops:
                self._refresh_status(rid)   # speed_cap / heading_hold of the stack that is now running

    @staticmethod
    def _op_word(op: str) -> str:
        """The button's name for messages."""
        return "Get up" if op == "getup" else "Ready"

    def _rejoin_hold(self, rid: str) -> None:
        """A re-armed robot holds zero for REJOIN_HOLD_S (halted "rejoining": out of the Coach, the kickoff does not
        wait for it), then plays again from a fresh brain whose ramp starts at zero. The match is not paused: the
        other robot keeps playing. E-stop / IMU / mux holds still win (halted() checks them first). Caller holds
        the lock. Only while a brain drives robots (BRAIN_MODES)."""
        self.prev[rid] = Cmd.stop("rejoining")
        b = self.brains.get(rid)
        if b is not None:
            b.reset()
            b.out = Cmd.stop("rejoining")
        if self.mode not in BRAIN_MODES:   # idle / a test: nothing drives it at once, the operator starts the next thing
            return
        self.rejoin[rid] = time.monotonic() + REJOIN_HOLD_S
        if self.flow is not None and (self.test or {}).get("flow") and rid in self.flow.cfg:
            self.say(f"{rid} re-armed mid-match: rejoins in {REJOIN_HOLD_S:.0f} s"
                     + (" (match paused: P resumes)" if self.flow.phase == "paused" else ""), robot=rid)

    def _pov_start(self, rid: str) -> None:
        """fcctl cam start (160x120 @ 5 fps MJPEG, measured 1.3 % of one Pi core, 0.13 Mbit/s) after a
        successful Ready. Runs on the op's worker thread, never the 30 Hz loop; an already running feed is fine."""
        host = self.cfg[rid].host
        if not host or not HOST_RE.fullmatch(host) or host.startswith("-"):
            return
        cmd = self._ssh_via(rid, ["ssh", *SSH_OPTS, "--", host, "bash ~/fc-v1/robot/fcctl.sh cam start"])
        if self.dry_run_ops:
            cmd = ["echo", "DRY-RUN:", *cmd]
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=30, cwd=FINAL_PROJECT)
        except (subprocess.TimeoutExpired, OSError) as e:
            self.say(f"robot {rid}: POV feed not started ({type(e).__name__})")
            return
        out = (p.stdout + p.stderr).strip()
        if p.returncode == 0 or "already running" in out:
            self.say(f"robot {rid}: POV feed on" + (" (dry run)" if self.dry_run_ops else ""), cmd=" ".join(cmd))
        else:
            self.say(f"robot {rid}: POV feed not started (rc {p.returncode}): {out[-200:]}")

    STATUS_WATCH_S = 15.0   # background fcctl status at most this often per robot for a stale phase (_status_watch)
    FALL_CHECK_S = (1.0, 5.0, 60.0)   # tilt suspicion: settle, retry every, give up after (s)
    LEGS_UP_PHASES = ("standing", "ready")   # fcctl phases with the walker's legs on

    def _status_watch(self, now: float) -> None:
        """Keep the card true to the robot when nobody re-checks it. A real robot gets a read-only fcctl status in
        its own thread (never two at once, never while one of its ops runs) when
          - it is e-stopped or has no link and its fcctl phase is older than PHASE_FRESH_S (every STATUS_WATCH_S):
            Nov 30, blue fell, was rebooted with its stack off, and the card kept a 200 s old phase "ready" (Get up
            offered, Home disabled) until an app restart;
          - its tilt throttle switched (tipped, or flopped back) since its last phase: the walker's own tilt cutoff
            turns the legs off without any e-stop the app could see (Nov 30, blue limp on its belly, G did nothing)."""
        if self.source != "camera" or self.dry_run_ops:
            return
        settle, every, give_up = self.FALL_CHECK_S
        for r in self.active:
            rid = r.id
            if not r.host or rid in self._watch_busy or (self.ops.get(rid) or {}).get("running"):
                continue
            since = now - self._watch_t.get(rid, -math.inf)
            age = self.phase_age(rid, now)
            stale = (rid in self.estops or rid in self.link_lost) and (age is None or age > PHASE_FRESH_S)
            sus, pt = self._fall_suspect.get(rid), self.robot_phase_t.get(rid)
            if sus is not None and (now - sus > give_up or (pt is not None and pt > sus) or rid in self.estops):
                self._fall_suspect.pop(rid, None)
                sus = None
            suspect = sus is not None and now - sus >= settle
            if not ((stale and since >= self.STATUS_WATCH_S) or (suspect and since >= every)):
                continue
            self._watch_t[rid] = now
            self._watch_busy.add(rid)

            def run(rid=rid):
                try:
                    self._refresh_status(rid)
                finally:
                    self._watch_busy.discard(rid)
            threading.Thread(target=run, daemon=True, name=f"fc-status-{rid}").start()

    def _battery_watch(self, now: float) -> None:
        """Keep each card's Battery line current without a press: a background fcctl battery every BATTERY_POLL_S per
        robot, only when a manual Battery is allowed (camera, idle: the ADC shares the IMU's I2C bus, so never while a
        robot walks) and nothing else is going on: no test / match / warm-up, no op or background status on that robot,
        and its phase off or homed (BATTERY_POLL_PHASES: it answered a status, and its walker is not up on the IMU).
        Out of the op slot, like _status_watch, so it never blocks a button; a failed read keeps the last good one.
        A robot op that can start the walker (Home / Ready / Re-arm / Get up) waits for this read first (robot_op).
        A match or test needs robots in phase ready, which this never reads, so it needs no wait."""
        if self.source != "camera" or self.dry_run_ops:
            return
        with self.lock:
            if self.mode != "idle" or self.test is not None or self.flow is not None:
                return
            todo = [r for r in self.active if r.host and r.id not in self._watch_busy
                    and self.robot_phase.get(r.id) in BATTERY_POLL_PHASES
                    and not (self.ops.get(r.id) or {}).get("running")
                    and now - max(self._batt_t.get(r.id, -math.inf), (self.battery.get(r.id) or {}).get("t", -math.inf))
                    >= BATTERY_POLL_S]
            for r in todo:
                self._batt_t[r.id] = now
                self._watch_busy.add(r.id)
                self._batt_reading[r.id] = threading.Event()
        for r in todo:
            def run(rid=r.id, done=self._batt_reading[r.id]):
                try:
                    self._refresh_battery(rid)
                finally:
                    self._watch_busy.discard(rid)
                    done.set()
            threading.Thread(target=run, daemon=True, name=f"fc-battery-{r.id}").start()

    def _refresh_battery(self, rid: str) -> None:
        """fcctl battery into self.battery without touching the op shown on the cards (_battery_watch)."""
        host = self.cfg[rid].host
        if not host or not HOST_RE.fullmatch(host) or host.startswith("-"):
            return
        cmd = self._ssh_via(rid, ["ssh", *SSH_OPTS, "--", host, "bash ~/fc-v1/robot/fcctl.sh battery"])
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=30, cwd=FINAL_PROJECT)
            res = {"out": (p.stdout + p.stderr)[-4000:], "rc": p.returncode}
        except (subprocess.TimeoutExpired, OSError) as e:
            res = {"out": str(e), "rc": -1}
        old = self.battery.get(rid)
        self._take_battery(rid, res)
        if not self.battery[rid]["ok"]:
            self._throttled(f"battery-{rid}", f"robot {rid}: background battery read failed: {self.battery[rid]['error']}",
                            every=600.0)
            if old and old.get("ok"):
                self.battery[rid] = old

    def _status_truth(self, rid: str, st: dict, t_asked: float, prev: str | None = None,
                      prev_t: float | None = None, own: dict | None = None) -> None:
        """A fcctl status asked at t_asked is robot evidence for the app's e-stop latch (caller does not hold the
        lock). prev / prev_t: the phase the app expected (and when it learned it) before this status.
          - Legs off while the app expected them on (prev standing / ready, now phase homed = lying / limp; the
            walker's own tilt cutoff, R3, a fall): the robot is DOWN. Latched by "robot" (reason "legs off"): zero
            commands, out of play, the card and G offer Get up.
          - A latch the ROBOT set (fallen cutoff, IMU fault, legs off, another laptop) ends when its stack is off
            (phase off: reboot / battery swap / stack stopped; only a confirmed Home, then Ready, brings it back) or
            it stands unlatched again (estopped false with the legs on, and its acks agree).
        Never on older evidence (asked before the latch or before the expectation), never while one of its ops runs,
        and never an operator press: that one needs a successful Home / Ready / Get up started after it. own: the
        status op this result belongs to (still marked running)."""
        with self.lock:
            ph = st.get("phase")
            cur = self.ops.get(rid)
            if cur is not None and cur is not own and cur.get("running"):
                return
            e = self.estops.get(rid)
            if e is None:
                if prev in self.LEGS_UP_PHASES and ph == "homed" and prev_t is not None and prev_t < t_asked:
                    self._latch(rid, "robot", confirmed=True, reason="legs off")
                    self.say(f"{rid} is DOWN: fcctl status says its legs are off (walker tilt cutoff or E-STOP). Set it on "
                             "its belly or feet, then Get up", robot=rid, phase=ph, was=prev)
                return
            if e["by"] != "robot" or t_asked <= e["t"]:
                return
            lk = self._lstat.get(rid) or {}
            if lk.get("connected") and lk.get("estopped") is True:
                return     # its acks still say latched: the robot is the authority, keep it
            off = ph == "off"
            if not off and not (st.get("estopped") is False and ph in self.LEGS_UP_PHASES):
                return
            if not off and self.mode != "idle":
                # standing unlatched again (R3 toggled, another laptop) while the brain may drive it: it would rejoin
                # play with no laptop action. Only Get up / Ready clears it then (stack off still clears: no legs).
                return
            self.estops.pop(rid)
            self.estop_cleared[rid] = time.monotonic()
            self.say(f"E-STOP on {rid} cleared: fcctl status says " + ("stack off (rebooted or stopped): Home it on the stand"
                     if off else "standing, not latched"), robot=rid, estop=e, phase=ph)
            self._rejoin_hold(rid)

    def _take_battery(self, rid: str, state: dict) -> None:
        """fcctl battery's JSON line -> self.battery[rid] (the card's Battery line; on demand or _battery_watch, idle
        only: the ADC sits on the I2C bus the IMU uses)."""
        res = None
        for line in reversed(state["out"].strip().splitlines()):
            try:
                res = json.loads(line)
            except ValueError:
                continue
            if isinstance(res, dict):
                break
            res = None
        b = (res or {}).get("battery") if isinstance((res or {}).get("battery"), dict) else {}
        ok = state["rc"] == 0 and bool(res and res.get("ok")) and b.get("volts") is not None
        err = None if ok else str((res or {}).get("error") or (state["out"].strip().splitlines() or ["no output"])[-1])[:160]
        self.battery[rid] = {"ok": ok, "pct": b.get("pct"), "volts": b.get("volts"),
                             "wall_power": (res or {}).get("wall_power"), "error": err, "t": time.monotonic()}

    def _take_status(self, rid: str, st: dict, t_asked: float, own: dict | None = None) -> None:
        """A fcctl status result asked at t_asked. Its phase is evidence only if nothing newer set the phase since
        it was asked (an op's own progress / result, a newer status): an older answer landing late (e.g. "ready"
        asked before Lie down (stay homed) finished) would rewrite the phase and make the next status look like
        "legs off". The reply's other fields (Pi health, stack options) are still kept."""
        self.robot_status[rid] = st
        if isinstance(st.get("battery"), dict) and st["battery"].get("volts") is not None:   # FC_STATUS_BATTERY=1
            self.battery[rid] = {"ok": True, **{k: st["battery"].get(k) for k in ("pct", "volts")},
                                 "wall_power": st["battery"]["volts"] < 5, "error": None, "t": time.monotonic()}
        prev, prev_t = self.robot_phase.get(rid), self.robot_phase_t.get(rid)
        set_t = self.robot_phase_set_t.get(rid)
        if (prev_t is not None and prev_t > t_asked) or (set_t is not None and set_t > t_asked):
            return                          # asked before the last phase change (a reset to unknown counts too)
        if isinstance(st.get("phase"), str):
            self._set_phase(rid, st["phase"])
        self._status_truth(rid, st, t_asked, prev, prev_t, own=own)

    def _refresh_status(self, rid: str) -> None:
        """fcctl status into robot_status without touching the op shown on the cards."""
        host = self.cfg[rid].host
        if not host or not HOST_RE.fullmatch(host) or host.startswith("-"):
            return
        t_asked = time.monotonic()
        cmd = self._ssh_via(rid, ["ssh", *SSH_OPTS, "--", host, "bash ~/fc-v1/robot/fcctl.sh status"])
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=60, cwd=FINAL_PROJECT)
        except (subprocess.TimeoutExpired, OSError):
            p = None
        for line in reversed(p.stdout.strip().splitlines() if p is not None and p.returncode == 0 else []):
            try:
                st = json.loads(line)
            except ValueError:
                continue
            if isinstance(st, dict):
                self._take_status(rid, st, t_asked)
                return
            break
        # no answer: the old phase is not evidence any more (the card says Check, never a stale Ready / Home).
        # Except "ready" while its bridge still acks: the acks are the live evidence (the card's own READY rule; a
        # robot that rebooted or lost its stack has no bridge), and one ssh lost on a slow network right after a
        # good Ready must not un-ready the robot and refuse Start until someone presses Check.
        if rid in self.robot_phase and self.robot_phase_set_t.get(rid, -math.inf) <= t_asked:
            if (self.robot_phase[rid] == "ready" and self.link is not None
                    and (self._lstat.get(rid) or {}).get("connected")):
                return
            self._set_phase(rid, None)
            self.say(f"robot {rid}: fcctl status failed (rc {None if p is None else p.returncode}): state unknown",
                     robot=rid)

    def _run_op(self, rid: str, state: dict, cmd: list[str], timeout: float) -> None:
        """Worker for an op with one result (status, battery, start, stop, bridge, stage, imu_test): run it, keep the
        output tail and rc in `state`. A status reply goes through _take_status, a battery reply through _take_battery."""
        cmd = self._ssh_via(rid, cmd, state)
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, cwd=FINAL_PROJECT)
            state["out"], state["rc"] = (p.stdout + p.stderr)[-4000:], p.returncode
        except subprocess.TimeoutExpired as e:
            state["out"], state["rc"] = f"timeout after {timeout}s\n{(e.stdout or '')}"[-4000:], -1
        except OSError as e:
            state["out"], state["rc"] = str(e), -1
        if state["op"] not in ("status", "battery"):
            state["running"] = False
        if state["op"] in ("stop", "bridge_start", "bridge_stop") and not self.dry_run_ops:
            self._set_phase(rid, None)        # changed on the Pi: unknown until the next status
        if state["op"] == "battery":
            self._take_battery(rid, state)
        try:
            if state["op"] == "status" and state["rc"] == 0:
                for line in reversed(state["out"].strip().splitlines()):
                    try:
                        st = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(st, dict):
                        self._take_status(rid, st, state["t0"], own=state)
                    break
        finally:
            state["running"] = False   # after the phase and latch: a client waiting for this status reads both at once
        self.say(f"robot {rid}: {state['op']} -> rc {state['rc']}", out=state["out"][-1500:])

    # ---- state for the UI ----------------------------------------------------------------
    STATE_SCHEMA = 2
    STATIC_KEYS = ("choices", "limits", "tests", "presets", "profiles", "events")   # left out of lite states
    LITE_PARAMS = ("match_s", "ball_decel", "stale_stop_s", "kickoff_x_frac", "countdown_s", "eye_fit_measured_field",
                   "free_kick", "free_kick_foot", "free_kick_place_tol_m")

    def config(self) -> dict:
        """What changes rarely: everything the lite /state leaves out (GET /api/config)."""
        with self.lock:
            return clean({"schema": self.STATE_SCHEMA, "params": self.params, "choices": CHOICES, "limits": LIMITS,
                          "tests": TESTS, "presets": self.presets(), "profiles": self.profiles(),
                          "events": list(self.events)[-30:]})

    def state(self, lite: bool = False) -> dict:
        """GET /state: everything the UI polls, JSON-safe. "t" is the server's time.monotonic(): a client sends it
        back as seen_t with a confirmed op (robot_op). lite (/state?lite=1): without STATIC_KEYS and with only
        LITE_PARAMS; GET /api/config carries what that leaves out."""
        with self.lock:
            now = time.monotonic()
            test = None
            if self.test:
                test = {k: v for k, v in self.test.items() if k not in ("t0", "output", "obs", "sent", "last_sent")}
                test["elapsed"] = round(now - self.test["t0"], 1)
                total = self.test.get("seconds", self.params["test_timeout_s"]) if self.test["name"] in ("goalie", "push_ball") else \
                    self.test.get("minutes", 0) * 60 if self.test["name"] == "autoplay" else None
                test["time_left"] = round(max(0.0, total - test["elapsed"]), 1) if total else None
                if "output" in self.test:
                    test["output"] = self.test["output"][-6000:]
            out = clean({
                "t": now, "source": self.source, "mode": self.mode, "test": test, "impl": self.impl_note,
                "run_dir": self.run.dir.name if self.run else None, "last_summary": self.last_summary,
                "field": asdict(self.field), "field_source": self.field_source, "field_json": list(self.field_json),
                "fit_size": list(self.fit_size), "robots": [asdict(r) for r in self.all_robots],
                "active": [r.id for r in self.active], "world": world_json(self.world, now),
                "truth": truth_json(self.sim.truth()) if self.sim else None,
                "cmds": {k: {"vx": c.vx, "vy": c.vy, "wz": c.wz, "tag": c.tag} for k, c in self.cmds.items()},
                "debug": self.debug, "link": self._lstat if self.link else None, "imu_bad": sorted(self.imu_bad),
                "mux_lost": sorted(self.mux_lost),
                "eye": self.eye.status() if self.eye else None, "params": self.params,
                "choices": CHOICES, "limits": LIMITS, "tests": TESTS, "presets": self.presets(),
                "preset": {"name": self.preset_name, "modified": self.preset_modified() if self.preset_name else [],
                           "profile": self.preset_profile, "note": self.preset_note, "stack": self.preset_stack},
                "estop": {rid: estop_view(rid, e, now, self.link is not None, self.sim is not None, ESTOP_RESEND_S)
                          for rid, e in self.estops.items()},
                "stack": {r.id: self.stack_info(r.id) for r in self.active},
                "profiles": self.profiles(), "udp_hosts": self.udp_hosts,
                "ops": self.ops, "robot_status": self.robot_status, "dry_run_ops": self.dry_run_ops, "battery": self.battery,
                "events": list(self.events)[-30:], "score": self.score, "loop": self.loop_stats,
                "play": self.play_state(now),
            })
            # homographies need more than clean()'s 4 decimals (perspective terms are ~1e-4)
            out["play"]["overlay"] = self.overlay()
            out["goals"] = clean(self.goals_state())
            try:
                out["ball"] = clean(self.ball_state())
            except Exception as e:  # noqa: BLE001 - a status read must never break /state
                out["ball"] = {"error": str(e)}
            out["schema"] = self.STATE_SCHEMA
            out["avail"] = OPS.availability(self)
            if lite:
                for k in self.STATIC_KEYS:
                    out.pop(k, None)
                out["params"] = {k: self.params[k] for k in self.LITE_PARAMS if k in self.params}
            return out

    def _eye_cal(self) -> dict | None:
        """The eye's calibration monitor (eye.cal_status(): state none|unverified|ok|suspect, why), or None."""
        f = getattr(self.eye, "cal_status", None) if self.eye is not None else None
        try:
            return f() if f else None
        except Exception:  # noqa: BLE001 - a status read must never break /state
            return None

    def stack_info(self, rid: str) -> dict:
        """The robot's running stack options (from fcctl status) vs the preset, with warnings."""
        st = self.robot_status.get(rid) or {}
        cap = st.get("speed_cap")
        cap = float(cap) if isinstance(cap, (int, float)) and not isinstance(cap, bool) else None
        hh = st.get("heading_hold") if st.get("heading_hold") in STACK_HEADING_HOLD else None
        kick = st.get("kick") if st.get("kick") in STACK_KICK else None
        back = self._robot_back_cap(rid)
        want, warns = self.preset_stack, []
        if self.link is not None or self.dry_run_ops:   # the sim has no walker cap
            mx = float(self.params.get("max_vx", 0))
            if cap is not None and mx > cap + 1e-9:
                warns.append(f"max_vx {mx:g} > robot speed cap {cap:g}: the walker clips it"
                             " (preset with a higher _stack speed_cap, then down + Ready)")
            elif cap is None and mx > STOCK_SPEED_CAP + 1e-9:
                warns.append(f"max_vx {mx:g} > stock walker cap {STOCK_SPEED_CAP}; robot cap unknown (press status)")
            if "speed_cap" in want and cap is not None and abs(want["speed_cap"] - cap) > 1e-6:
                warns.append(f"preset wants speed cap {want['speed_cap']:g}, robot runs {cap:g}: down, then Ready")
            if "heading_hold" in want and hh is not None and want["heading_hold"] != hh:
                warns.append(f"preset wants heading hold {want['heading_hold']}, robot runs {hh}: down, then Ready")
            if "back_cap" in want and back is not None and abs(want["back_cap"] - back) > 1e-6:
                warns.append(f"preset wants back cap {want['back_cap']:g}, robot runs {back:g}: down, then Ready")
            if self.params.get("free_kick", "off") != "off" and kick == "off":
                warns.append("free kick on, robot runs no kick controller: down, then Home (adds --kick on)")
        return {"speed_cap": cap, "back_cap": back, "heading_hold": hh, "kick": kick, "known": bool(st), "want": want,
                "warn": warns}

    def play_state(self, now: float) -> dict:
        """What the Play screen shows beyond the world: flow, labels, ticker, banners, lights.
        Caller holds the lock."""
        moving = self.mode in ("play", "match", "warmup") and (self.flow is None or self.flow.phase in ("play", "kickoff",
                                                                                                    "celebrate", "free_kick"))
        lstat = self._lstat if self.link else None
        cal = self._eye_cal()
        cal_note = calibration_note(cal)
        seen = {rid for rid, o in (self.world.robots.items() if self.world else [])
                if now - o.t <= self.params["stale_stop_s"]}
        active = {r.id for r in self.active}
        robots = {}
        for r in self.all_robots:
            dbg = self.debug.get(r.id) or {}
            hl = health(self.source, r.id in active, r.id in seen, (lstat or {}).get(r.id), self.link is not None,
                        self.ops.get(r.id), self.robot_phase.get(r.id), r.id in self.imu_bad, r.id in self.mux_lost,
                        estopped=r.id in self.estops)
            nr = self.not_ready(r.id)
            # --dry-run-ops without a link: the pretend robot's "ready" counts as linked, so the flow can be rehearsed
            pretend = self.dry_run_ops and self.link is None and self.sim is None
            if pretend and self.robot_phase.get(r.id) == "ready" and r.id not in self.estops and r.id in active:
                hl = {"level": "ok", "text": "ready (pretend robot)"}
            if cal_note and r.id in active and hl["level"] in ("ok", "warn"):
                hl = {**hl, "text": f"{hl['text']} · {cal_note}"}   # poses come from an unconfirmed calibration
            auto_me = self.auto is not None and r.id == (self.test or {}).get("robot")
            warm_me = self.warm is not None and r.id in self.warm.cfg
            robots[r.id] = {
                "action": self.auto.json(now)["words"] if auto_me else
                self.warm.json(now)["robots"][r.id]["words"] if warm_me else
                action_label(dbg, getattr(self.cmds.get(r.id), "tag", "")),
                "role": dbg.get("role"),
                "health": hl,
                "ready": r.id in active and nr is None,     # the Start check (not_ready), also for the pips
                "estop": estop_view(r.id, self.estops[r.id], now, self.link is not None, self.sim is not None,
                                    ESTOP_RESEND_S) if r.id in self.estops else None,
                "not_ready": nr,   # why a Play mode cannot start with it (None = can)
                "phase": self.robot_phase.get(r.id), "playing": r.id in self.playing,
                "phase_age": None if self.phase_age(r.id, now) is None else round(self.phase_age(r.id, now), 1),
                "setup": warn_ready(self.robot_card(r.id, now), battery_warning(self.battery.get(r.id), now)),
                "cam": self.cams[r.id].status() if r.id in self.cams else None,
            }
        cam = []
        if self.eye is not None and getattr(self.eye, "paused", False):
            cam = [{"robot": None, "team": None, "level": "bad", "kind": "camera",
                    "text": "CAMERA PAUSED: the overhead picture is frozen - robots stop (stale). Check the phone"}]
        if (cal or {}).get("state") == "suspect":
            why = (cal.get("why") or "floor tags moved").replace("; last pose kept", "")   # said once, below
            cam.append({"robot": None, "team": None, "level": "warn", "kind": "calibration",
                        "text": f"CALIBRATION UNVERIFIED: {why} - last camera pose kept;"
                                " eye.recalibrate when idle if it persists"})
        auto = self.auto.json(now) if self.auto else None
        auto_b = [{"robot": self.auto.rid, "team": self.cfg[self.auto.rid].team, "kind": "autoplay", **self.auto.banner}] \
            if self.auto and self.auto.banner else []
        return {"flow": self.flow.json(now, self.params) if self.flow else None, "last_match": self.last_match,
                "auto": auto, "warmup": self.warm.json(now) if self.warm else None,
                "playing": self.playing, "variants": variants([r.id for r in self.active]), "robots": robots,
                "ticker": list(self.ticker.items)[-12:],
                "banners": cam + safety_banners(self.cfg, [r.id for r in self.active], self.estops, self.ops, now,
                                          self.link is not None, self.sim is not None, ESTOP_RESEND_S)
                + auto_b
                + banners(self.cfg, [p for p in self.playing if p not in self.estops], moving, self.cmds, self.imu_bad,
                          self.mux_lost, lstat, self.link is not None),
                "overlay": None,   # set by state() at full precision
                "recording": bool(self.recorder)}

    # ---- mode switch (home screen: Simulation / Play) ----------------------------------------
    restart_hook = None   # main() sets it: callable(source, preset) that replaces this process with the other source

    def busy_reason(self) -> str:
        """Why the app should not restart now ("" = free). Caller holds the lock."""
        if self.mode == "match" and self.flow is not None and self.flow.phase == "paused":
            return "a match is paused: End match first"
        if self.mode != "idle":
            return f"{self.mode} is running: Stop (Space) first" + (", then End match" if self.mode == "match" else "")
        running = [f"{rid} {o.get('op')}" for rid, o in self.ops.items() if o.get("running")]
        return f"wait for {', '.join(running)}" if running else ""

    def switch_source(self, source: str) -> dict:
        """Restart as the other source (same flags otherwise). Replies first; the restart zeroes every robot,
        closes camera/link cleanly, then replaces the process. Robots on a running bridge also stop by the
        dead-man while the laptop restarts."""
        if source == self.source:
            return {"ok": True, "source": source, "restarting": False}
        if self.restart_hook is None:
            return {"ok": False, "error": "this app was not started by fc.app main(): restart it with the other --source"}
        with self.lock:
            why = self.busy_reason()
            preset = self.preset_name     # reloaded after the restart (unsaved live params are not kept)
        if why:
            return {"ok": False, "error": why}
        self.say(f"switching to {source}: restarting the app" + (f" with preset {preset}" if preset else ""))
        threading.Thread(target=self._restart, args=(source, preset), daemon=True, name="fc-restart").start()
        return {"ok": True, "source": source, "restarting": True, "preset": preset}

    def _restart(self, source: str, preset: str | None = None) -> None:
        """Thread: close everything, then replace this process (restart_hook)."""
        time.sleep(0.25)          # let the HTTP reply leave first
        self.close()
        self.restart_hook(source, preset)

    def close(self) -> None:
        """Clean shutdown (Ctrl-C, SIGTERM, mode switch): zero every robot, end the run in progress as "aborted" with
        its summary and video finished, stop the loop thread, close the POV feeds, the link and the eye."""
        rec = self.recorder      # before stop(): ending a run hands the recorder off
        self.stop()
        with self.lock:
            if self.test is not None:   # a run in progress (Ctrl-C / SIGTERM / restart): summary + video finished
                try:
                    self._finish("aborted", ended_why="app closed")
                except Exception as e:  # noqa: BLE001 - closing must go on
                    print(f"close: finishing the run failed: {e}", flush=True)
        if rec is not None:
            rec.close()        # waits for the file to be finished (ffmpeg: also when this process dies)
        if self._finishing is not None:
            self._finishing.join(5)   # summary.json of the run just ended
        self._stop = True
        for c in self.cams.values():
            c.close()
        if self.link:
            self.link.stop_all()
            self.link.close()
        if self.eye:
            self.eye.close()


# ---------------------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------------------
def make_handler(app: App):
    """The request handler class for this app. GET: the two pages, the UI kit, /state, /api/ops, /api/config,
    pictures (/view.jpg, /frame.jpg, /cam/<robot>.jpg), /runs and /ball_track. POST (JSON, from this server's
    own pages only): /api/op, and the older routes /action /params /robot /preset /ballcal /robotcal."""
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):  # quiet
            pass

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            try:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            except (ConnectionResetError, BrokenPipeError):
                pass    # the browser dropped an image poll (tab hidden / navigated): not an app error

        def _json(self, obj, code: int = 200) -> None:
            self._send(code, json.dumps(obj).encode(), "application/json")

        def do_GET(self):  # noqa: N802
            """Static pages and read-only JSON / pictures; 404 for anything else. Paths are matched whole, so no
            request can name a file outside ui/ or a run folder."""
            path = self.path.split("?")[0]
            if path in ("/", "/play", "/home"):     # the operator screen (one screen, Dec 2); /play, /home: old links
                return self._send(200, (UI / "play.html").read_bytes(), "text/html; charset=utf-8")
            if path in ("/ops", "/index.html"):
                return self._send(200, (UI / "index.html").read_bytes(), "text/html; charset=utf-8")
            m = re.fullmatch(r"/kit/([\w\-]+)\.(css|js)", path)
            if m and (UI / "kit" / f"{m[1]}.{m[2]}").is_file():     # the UI kit (fc/ui/kit): tokens, primitives
                ctype = "text/css; charset=utf-8" if m[2] == "css" else "text/javascript; charset=utf-8"
                return self._send(200, (UI / "kit" / f"{m[1]}.{m[2]}").read_bytes(), ctype)
            if path == "/view.jpg":     # clean camera frame for the Play screen (encoded here, not in the loop)
                jpg = app.eye.view_jpeg() if app.eye else None
                return self._send(200, jpg, "image/jpeg") if jpg else self._send(404, b"no frame", "text/plain")
            m = re.fullmatch(r"/cam/([\w\-]+)\.jpg", path)
            if m:
                feed = app.cams.get(m[1])
                jpg = feed.latest() if feed else None
                return self._send(200, jpg, "image/jpeg") if jpg else self._send(404, b"no feed", "text/plain")
            if path == "/state":
                return self._json(app.state(lite="lite=1" in self.path))
            if path == "/api/ops":
                return self._json(OPS.manifest(app))
            if path == "/api/config":
                return self._json(app.config())
            if path == "/runs":
                return self._json(list_runs(app.runs_root))
            if path == "/ball_track":
                q = dict(p.split("=", 1) for p in self.path.partition("?")[2].split("&") if "=" in p)
                try:
                    since = float(q.get("since", "-inf"))
                except ValueError:
                    since = -math.inf
                pts = [[round(v, 4) for v in p] for p in app.ball_track(since - 1e-3)]
                return self._json({"now": time.monotonic(), "points": [p for p in pts if p[0] > since]})
            if path == "/frame.jpg":
                jpg = app.frame_jpeg()
                return self._send(200, jpg, "image/jpeg") if jpg else self._send(404, b"no frame", "text/plain")
            m = re.fullmatch(r"/runs/([\w\-]+)/(summary\.json|params\.json|sim_eval\.txt)", path)
            if m and (app.runs_root / m[1] / m[2]).exists():
                return self._send(200, (app.runs_root / m[1] / m[2]).read_bytes(), "text/plain; charset=utf-8")
            self._send(404, b"not found", "text/plain")

        def _post_allowed(self) -> bool:
            """Block cross-site POSTs: JSON content type forces a CORS preflight (which we never
            answer), and a browser-sent Origin must be this server's own."""
            if self.headers.get_content_type() != "application/json":
                return False
            origin = self.headers.get("Origin")
            return origin is None or origin in self.server.allowed_origins

        def do_POST(self):  # noqa: N802
            """403 cross-site, 400 bad JSON. /api/op: 200 ok, 404 unknown op, 400 bad arguments, 409 refused or
            unavailable. The older routes: 200 ok, 400 not."""
            if not self._post_allowed():
                return self._json({"ok": False, "error": "forbidden: JSON from this page only"}, 403)
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("body must be a JSON object")
            except ValueError as e:
                return self._json({"ok": False, "error": f"bad JSON: {e}"}, 400)
            if self.path == "/api/op":
                res = OPS.call(app, body.get("op"), body.get("args", {}))
                code = 200 if res.get("ok") else {"unknown_op": 404, "bad_args": 400}.get(res.get("code"), 409)
                return self._json(res, code)
            route = {"/action": app.action, "/params": app.set_params, "/robot": app.robot_op,
                     "/preset": app.preset, "/ballcal": app.ballcal, "/robotcal": app.robotcal}.get(self.path)
            if route is None:
                return self._json({"ok": False, "error": "not found"}, 404)
            res = route(body)
            self._json(res, 200 if res.get("ok") else 400)

    return H


def serve(app: App, host: str, port: int) -> ThreadingHTTPServer:
    """Start the HTTP server on a daemon thread (one thread per request) and return it. POSTs are accepted only
    from its own origins: loopback, plus `host` when it is a specific address."""
    srv = ThreadingHTTPServer((host, port), make_handler(app))
    srv.daemon_threads = True
    p = srv.server_address[1]
    names = {"127.0.0.1", "localhost"} | ({host} if host not in ("", "0.0.0.0", "::") else set())
    srv.allowed_origins = {f"http://{h}:{p}" for h in names}  # POSTs from other origins get 403
    threading.Thread(target=srv.serve_forever, daemon=True, name="fc-http").start()
    return srv


def _udp_arg(s: str) -> tuple[str, str]:
    """argparse type for --udp-host: "ID=ADDRESS" -> (id, address)."""
    rid, sep, addr = s.partition("=")
    if not sep or not rid or not HOST_RE.fullmatch(addr):
        raise argparse.ArgumentTypeError("use ID=ADDRESS, e.g. blue=192.168.1.42")
    return rid, addr


def _without_source(argv: list[str], flags: tuple[str, ...] = ("--source",)) -> list[str]:
    """argv minus --source X / --source=X (a mode switch keeps every other flag); flags: which options to drop."""
    out, skip = [], False
    for x in argv:
        if skip:
            skip = False
        elif x in flags:
            skip = True
        elif not any(x.startswith(f + "=") for f in flags):
            out.append(x)
    return out


def restart_argv(source: str, preset: str | None, argv: list[str]) -> list[str]:
    """fc.app arguments for a mode switch: the other source, the same flags, the loaded preset (none loaded =
    --preset base, so the restart does not fall back to the default preset)."""
    return ["--source", source, *_without_source(argv, ("--source", "--preset")), "--preset", preset or "base"]


DEFAULT_PRESET = "play"   # the demo preset loads at start unless --preset says otherwise (--preset base = none)


def start_preset(arg: str | None, available: list[str]) -> str | None:
    """--preset value -> preset to load at start (None = base params). No flag: DEFAULT_PRESET if it exists."""
    if arg is None:
        return DEFAULT_PRESET if DEFAULT_PRESET in available else None
    return None if arg == "base" else arg


def main(argv=None) -> None:
    """python -m fc.app: parse the flags, build the App, load the start preset, start the loop and the HTTP
    server, then wait. Ctrl-C or SIGTERM closes cleanly (App.close). A mode switch re-executes this process with
    the other --source (restart_hook)."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["sim", "camera"], default="sim")
    ap.add_argument("--robots", default=None, help="comma list of robot ids to control (default: all in robots.json)")
    ap.add_argument("--port", type=int, default=8800)
    ap.add_argument("--host", default="127.0.0.1", help="default loopback only; a LAN IP serves the UI to other devices (POSTs must come from that same address)")
    ap.add_argument("--video", default=None, help="camera source: video file, image folder, or 'synthetic'")
    ap.add_argument("--camera", default="phone", help="live camera name or index (fieldcam capture)")
    ap.add_argument("--capture", choices=["child", "inproc"], default=None, help="live camera capture: child process (default) or inproc (the old in-process grabber; sets FC_CAPTURE)")
    ap.add_argument("--lens", choices=["ultra", "main", "keep"], default=None,
                    help="phone lens: ultra (0.5x, default), main (1x), keep (leave the camera as macOS has it); sets FC_CAM_LENS")
    ap.add_argument("--dry-run-ops", action="store_true", help="robot ops print their ssh command instead of running it")
    ap.add_argument("--no-link", action="store_true", help="camera source: compute commands but send nothing")
    ap.add_argument("--udp-host", action="append", type=_udp_arg, default=[], metavar="ID=ADDR",
                    help="control packets to this address instead of the ssh host (overrides robots.json udp_host)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--preset", default=None, help=f"load this preset at start (default {DEFAULT_PRESET}; 'base' ="
                    " params.json + defaults only; a mode switch passes the loaded one on)")
    argv = list(sys.argv[1:] if argv is None else argv)
    a = ap.parse_args(argv)
    if a.capture:
        os.environ["FC_CAPTURE"] = a.capture   # read by fc.eye.Eye
    if a.lens:
        os.environ["FC_CAM_LENS"] = a.lens     # read by fc.eye (lens_choice), also in the capture child
    app = App(a.source, a.robots.split(",") if a.robots else None, video=a.video, camera=a.camera,
              dry_run_ops=a.dry_run_ops, seed=a.seed, no_link=a.no_link, udp_hosts=dict(a.udp_host))
    preset = start_preset(a.preset, app.presets())
    if preset:
        res = app.preset({"op": "load", "name": preset})
        if not res.get("ok") or res.get("errors"):
            print(f"preset {preset}: {res.get('error') or '; '.join(res.get('errors') or [])}", flush=True)
    app.restart_hook = lambda src, preset=None: os.execv(sys.executable, [sys.executable, "-m", "fc.app",
                                                                         *restart_argv(src, preset, argv)])
    app.start()
    srv = serve(app, a.host, a.port)
    print(f"Pupper FC v1: http://{a.host}:{a.port}/   source {a.source}, robots {','.join(r.id for r in app.active)},"
          f" preset {app.preset_name or 'base (none)'}   Ctrl-C to quit", flush=True)
    def _term(*_a):            # kill / SIGTERM: the same clean exit as Ctrl-C (run summary + video finished)
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        app.close()
        srv.shutdown()


if __name__ == "__main__":
    main()

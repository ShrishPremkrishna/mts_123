"""fc.ctl: terse command line for a running fc app (overseer agent, batch floor sessions). Stdlib only.

    cd final_project && python -m fc.ctl [--url http://127.0.0.1:8800] <command> ...

    status                                  one header line + one line per active robot
    ops [--json]                            every operation the app accepts (the same list the UI is built
                                            from): name, key, enabled now or why not, parameters
    op <name> [k=v ...]                     run one operation by name (POST /api/op); values are JSON when
                                            they parse (robots='["blue"]', confirm=true), else strings.
                                            Prints the JSON reply; exit 0 ok / 1 refused
    check <robot> [--ball] [--yaw DEG]      RUNBOOK gates (seen, eye fps/calib, auth, RTT, loss, not halted)
    ready <robot> [--preset NAME] [--home] [--pov on|off]  fcctl ready (stands; re-arms an e-stop). --home: allowed to HOME the legs
                                            --back-cap X (with --home): walker backward cap 0.30..0.60 for this start
    getup <robot>                           fallen / e-stopped robot back into play, NO homing (~20 s): set it on its
                                            belly or feet first. Refuses on its side, a dead stack, an IMU-fault latch
    down <robot> [--keep-stack]             fcctl down (lie down; --keep-stack keeps it homed)
    estop <robot|all>                       link E-STOP, waits for the robot's confirmation (3.5 s)
    pi <robot>                              fcctl status: Pi temp/throttle/load, phase, bridge, latch, lean;
                                            2nd line: CPU governor/MHz, fan, top 5 processes by CPU
                                            (fails at >= 80 C or no answer; warns at >= 75 C)
    preset <name|base>                      load a preset (base = params.json + defaults)
    set key=val ...                         live params
    drive <robot> vx vy wz secs             timed teleop pulse in m/s and rad/s (clipped to max_*), then stop
    stop                                    zero speed to every robot (ends the running test)
    test <name> [k=v ...] [--wait]          step vx= vy= wz= seconds= | goto x= y= [yaw=DEG] | deadman [vx= mute_s=]
                                            | push_ball | goalie | match | sim_eval args="..." | imu_test seconds= ...
                                            | autoplay [minutes=N (0 = until stop) alternate=false reset=none
                                              after_roll=attack reset_vx=0.15]: hands-off solo loop
                                            (all take robot=, sim tests scenario=)
    show warmup [loops=N] [--wait]          demo warm-up (op show.warmup, Play key W); again = end it at the kickoff spots
    show kickoff [--wait]                   match kickoff (K); --wait follows the match like `show watch`
    show go                                 operator override (P): start the countdown without waiting for
                                            the spots / the ball at the centre
    show watch                              follow the match: phases, a large 3-2-1 countdown, goals, full time
                                            (Ctrl-C only stops watching; the match goes on)
    last [n]                                summaries of the last n runs (default 5)
    ballcal [X Y] [--k K] | --show          ball HSV range from the live frame: at pixel X Y, else the most
                                            saturated compact blob in the field; applied live, saved to
                                            fc/config/ball_color.json. --show: current range + candidates
    robotcal <robot> [--k K] | --show       robot tag-board colour for the eye's blob tracking (tag blurred
                                            at speed): robot still, tag in view; samples the board around
                                            the tag, applied live, saved to fc/config/robot_colors.json.
                                            --show: current range, fixes by source, candidates in field
    rollcal [--secs S] [--apply]            roll the ball across the field a few times (no robot near it):
                                            fits the rolling deceleration and prints the ball_decel to set
                                            (--apply sets it live; keep it with a preset save)
    batch <file> [--from N] [--no-pause [--max-pause S]] [--stop-at-pause]

Batch files: one command per line as typed after `python -m fc.ctl`; `#` comments; `sleep N`; `pause [N] msg`.
A pause waits for Enter on a terminal; with --no-pause it sleeps N s; otherwise (no terminal, or --stop-at-pause)
the batch exits 4 and prints the --from line to resume. Tests in a batch always wait. The batch stops at the first
failure (exit 1) or health stop (exit 3: e-stop, IMU bad, mux lost, edge, operator STOP, loop error,
2 lost_tag runs in a row).

Exit codes: 0 ok, 1 failed, 2 usage, 3 health stop, 4 paused, 130 interrupted (a running test gets STOP).
In sim without --dry-run-ops robot ops are skipped (they would ssh the real robot); ready clears the sim e-stop.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import signal
import sys
import time
import urllib.error
import urllib.request

# The module docstring above is printed as the --help text (build_parser): notes for readers of the code go here.
#
# fc.ctl never talks to a robot or the camera. Every command is one or more HTTP calls to the running app
# (fc/app.py make_handler): GET /state (the whole picture, App.state), /runs, /runs/<run>/summary.json, /api/ops,
# /ball_track; POST /action (stop, estop, test, teleop: App.action), /robot (fcctl over ssh, run by the app:
# App.robot_op), /preset, /params, /api/op (the named operations of fc/ops.py), /ballcal, /robotcal. Replies are
# JSON; a refused POST comes back as {"ok": false, "error": ...} with a 4xx status.
# No threads: a command that starts something (a test, a robot op) polls /state until it has ended.
# On the camera source ready / getup / down / test / drive / show move real robots.
# Units on the command line: metres, m/s, rad/s, seconds; headings in degrees (the app's JSON has radians).

DEFAULT_URL = "http://127.0.0.1:8800"
# Test results that end a batch: something stopped the robot, or the operator did.
HEALTH_RESULTS = {"estop", "estopped", "imu_bad", "mux_lost", "loop_error", "edge", "stopped", "replaced"}
# ...except deadman's own "stopped" (= came to rest after the mute; it carries stop_time_s), see is_health_stop.
# lost_tag (camera lost the robot > stale_stop_s; the app already zeroed it) ends a batch only twice in a row.
LOST_TAG_STREAK = 2
TEST_KEYS = {"step": {"vx", "vy", "wz", "seconds"}, "deadman": {"vx", "mute_s"}, "goto": {"x", "y", "yaw", "target"},
             "sim_eval": {"args"}, "push_ball": set(), "goalie": set(), "match": set(),
             "autoplay": {"minutes", "alternate", "reset", "after_roll", "reset_vx"}}
COMMON_KEYS = {"robot", "scenario"}
IMU_KEYS = {"robot", "seconds", "mode", "condition"}
ALIASES = {"push": "push_ball", "imu": "imu_test"}
STATUS_WAIT_S = 65.0    # wait this long for an in-flight fcctl status before sending another robot op
READY_PHASES = {"homed", "standing", "ready"}     # stack running: ready stands/re-arms, never homes
POLL_S = 0.25
SEEN_TESTS = {"step", "deadman", "goto", "push_ball", "goalie", "autoplay"}   # wait for a fresh observation before these
SEEN_WAIT_S, SEEN_MAX_AGE_S = 3.0, 0.3


# Exceptions carry the process exit code (main() returns .code).
class Fail(Exception):
    """A command failed: the app refused or is unreachable, a check failed, a robot op failed. Exit 1."""
    code = 1


class HealthStop(Fail):
    """Something stopped the robot, or the operator did: a run result that is_health_stop, a lie-down cut short by
    E-STOP, LOST_TAG_STREAK lost_tag runs in a batch. Exit 3. A Fail, so it ends a batch too."""
    code = 3


class Paused(Exception):
    """A batch stopped at a `pause` line (no terminal, --stop-at-pause, or the operator answered q). Exit 4. Not a
    Fail: run_batch has already printed the line to resume from, nothing went wrong."""
    code = 4


class Usage(Exception):
    """Bad command line or batch line; also what Parser.error raises instead of argparse's own exit. Exit 2."""
    code = 2


# ---------------------------------------------------------------------------------------
# small formatting helpers (pure)
# ---------------------------------------------------------------------------------------
def num(v, nd: int = 2) -> str:
    """Compact number: None -> '-', floats rounded, trailing zeros trimmed."""
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        s = f"{v:.{nd}f}".rstrip("0").rstrip(".")
        return "0" if s in ("-0", "") else s
    return str(v)


def pct(v) -> str:
    """A fraction as a percent with enough digits for link loss (0.002 -> '0.2%', not num()'s '0')."""
    if v is None or isinstance(v, bool) or not isinstance(v, (int, float)):
        return "-"
    return num(float(v) * 100, 2) + "%"


def deg(rad) -> str:
    """Radians -> whole degrees as text, '-' for None."""
    return "-" if rad is None else f"{math.degrees(rad):.0f}"


def pose_str(p) -> str:
    """[x, y, yaw_rad] or {x, y, yaw} -> (x,y,yaw deg)."""
    if not p:
        return "-"
    x, y, yaw = (p.get("x"), p.get("y"), p.get("yaw")) if isinstance(p, dict) else (list(p) + [None] * 3)[:3]
    return f"({num(x)},{num(y)},{deg(yaw)}°)"


def short(s, n: int = 120) -> str:
    """One line: every run of whitespace (newlines too) becomes one space; cut to n characters with '...'."""
    s = " ".join(str(s).split())
    return s if len(s) <= n else s[: n - 3] + "..."


def parse_value(s: str):
    """k=v value: JSON (numbers, true/false, null, lists) else the raw string."""
    try:
        return json.loads(s)
    except ValueError:
        return s


def parse_kv(items: list[str]) -> dict:
    """['k=v', ...] -> dict, values through parse_value. Raises Usage on an item without '=' or without a key."""
    out = {}
    for it in items:
        k, sep, v = it.partition("=")
        if not sep or not k:
            raise Usage(f"expected key=value, got {it!r}")
        out[k] = parse_value(v)
    return out


def test_name(name: str) -> str:
    """The app's test name for a short one (ALIASES: push, imu)."""
    return ALIASES.get(name, name)


def test_body(name: str, kv: dict) -> dict:
    """ctl test arguments -> the app's /action body. Unknown keys are refused (typos fail early)."""
    name = test_name(name)
    if name not in TEST_KEYS:
        raise Usage(f"unknown test {name!r}; one of {sorted(TEST_KEYS) + ['imu_test']}")
    bad = set(kv) - TEST_KEYS[name] - COMMON_KEYS
    if bad:
        raise Usage(f"{name} does not take {sorted(bad)}; takes {sorted(TEST_KEYS[name] | COMMON_KEYS)}")
    body = {"action": "test", "test": name, **{k: v for k, v in kv.items() if k not in ("x", "y", "yaw", "target")}}
    if name == "goto":
        if "target" in kv:
            t = kv["target"]
            tgt = [parse_value(v) for v in t.split(",")] if isinstance(t, str) else t
        elif "x" in kv and "y" in kv:
            tgt = [kv["x"], kv["y"]]
            if kv.get("yaw") is not None:
                if not isinstance(kv["yaw"], (int, float)):
                    raise Usage("goto yaw is a number in degrees")
                tgt.append(round(math.radians(kv["yaw"]), 4))
        else:
            raise Usage("goto needs x= y= [yaw=DEG] (or target=x,y[,yaw_rad])")
        body["target"] = tgt
    if name == "sim_eval" and "args" in kv:
        body["args"] = str(kv["args"])
    return body


def is_health_stop(s: dict | None) -> bool:
    """A test result that should end a batch. The app names two different things "stopped": the operator's
    STOP (any test) and a deadman run whose robot came to rest (has stop_time_s): only the first is a stop."""
    if not s:
        return True
    r = s.get("result")
    if r == "stopped" and "stop_time_s" in s:
        return False
    return r in HEALTH_RESULTS


def fmt_pass(p) -> str:
    """A summary's "pass" field -> text. It is one bool, or a dict of named checks; None shows as '-'."""
    if isinstance(p, dict):
        return " ".join(f"{k}={'-' if v is None else 'ok' if v else 'FAIL'}" for k, v in p.items())
    return "-" if p is None else ("ok" if p else "FAIL")


def run_test_name(s: dict, run: str | None) -> str:
    """The test's name: from the summary, else from the run folder name (runlog.RunLog names the folders)."""
    if s.get("test"):
        return s["test"]
    if not run or "-" not in run:
        return "?"
    name = run.split("-", 1)[1]           # <UTC>-<test>, plus -N when two runs start in the same second
    base, _, n = name.rpartition("-")
    return base if base and n.isdigit() else name


def key_line(test: str, s: dict) -> str | None:
    """The test's own numbers, one line."""
    g = s.get
    if test == "step":
        return (f"cmd {g('cmd')} gain_lin {num(g('gain_lin'))} gain_wz {num(g('gain_wz'))} latency {num(g('latency_s'))}s"
                f" onset {num(g('onset_s'))}s bias {num(g('heading_bias_deg'), 1)}° lateral {num(g('lateral_m'))}m"
                f" drift {num(g('yaw_drift_deg_per_m'), 1)}°/m dist {num(g('dist_m'))}/{num(g('cmd_dist_m'))}m"
                f" pass {fmt_pass(g('pass'))}")
    if test == "deadman":
        return (f"stop_time {num(g('stop_time_s'))}s coast {num(g('coast_m'), 3)}m speed_before {num(g('speed_before'))}"
                f" vx {num(g('vx'))} mute {num(g('mute_s'))}s pass {fmt_pass(g('pass'))}"
                + (" (sim emulated ttl)" if g("emulated") else ""))
    if test == "goto":
        return (f"target {g('target')} final {pose_str(g('final'))} pos_err {num(g('pos_err_m'), 3)}m"
                f" heading_err {num(g('heading_err_deg'), 1)}° pass {fmt_pass(g('pass'))}")
    if test == "push_ball":
        b = g("ball")
        return f"ball at end ({num(b.get('x'))},{num(b.get('y'))})" if b else "ball at end -"
    if test == "goalie":
        extra = "".join(f" {k} {num(g(k))}" for k in ("missed", "unclear") if g(k))
        return f"conceded {num(g('conceded'))} saved {num(g('saved'))} shots {num(g('shots'))}{extra}"
    if test == "match":
        sc = g("score") or {}
        score = " - ".join(f"{k} {v}" for k, v in sc.items()) if isinstance(sc, dict) else num(sc)
        return f"score {score or '-'} touches {num(g('touches'))} goals {short(g('goals'), 60) if g('goals') else '-'}"
    if test == "autoplay":
        return (f"goals {num(g('goals'))} own {num(g('own_goals'))} cycles {num(g('cycles'))}"
                f" time/goal {num(g('time_per_goal_s'), 1)}s reset {num(g('reset_s'), 1)}s"
                f" interventions {num(g('interventions'))} attack timeouts {num(g('attack_timeouts'))}")
    if test == "sim_eval":
        tail = [x for x in str(g("output_tail") or "").splitlines() if x.strip()][-3:]
        return f"rc {num(g('returncode'))}" + ("".join(f"\n  | {short(x, 150)}" for x in tail))
    return None


def autoplay_line(t: dict) -> str:
    """Running autoplay -> one progress line (printed when it changes)."""
    return (f"autoplay {t.get('phase')}: goals {num(t.get('goals'))} cycles {num(t.get('cycles'))}"
            f" interventions {num(t.get('interventions'))}" + (f" | {t['banner']}" if t.get("banner") else ""))


def robot_line(rid: str, m: dict) -> str:
    """One robot's block of the run metrics (runlog.Metrics.summary) -> one line."""
    return (f"{rid}: seen {num(m.get('seen_frac'))} path {num(m.get('path_m'))}m stale {num(m.get('stale_stops'))}"
            f" rev {num(m.get('wz_reversals'))}/{num(m.get('fast_reversals'))}fast spin {num(m.get('spin_frac'))}"
            f" vx_rev {num(m.get('vx_rev_per_min'))}/min useless {pct(m.get('vx_rev_useless'))}"
            f" tilt>20 {pct(m.get('tilt20_frac'))} max {num(m.get('tilt_max_deg'))}"
            f" imu {m.get('imu_worst') or '-'} loss {pct(m.get('loss'))} rtt95 {num(m.get('rtt_p95_ms'), 1)}ms"
            f" final {pose_str(m.get('final'))}")


def fmt_summary(s: dict | None, run: str | None = None, run_dir: str | None = None, compact: bool = False) -> list[str]:
    """summary.json (or the app's last_summary) -> at most 6 short lines (2 with compact)."""
    run = run or (s or {}).get("run")
    if not s:
        return [f"{run or '?'}: no summary (still running, or the app was stopped)"]
    test = run_test_name(s, run)
    m = s.get("metrics") or {}
    head = (f"{str(s.get('result', '?')).upper()} {test}{' ' + s['robot'] if s.get('robot') else ''}"
            f" {num(s.get('time_s', m.get('time_s')), 1)}s preset {s.get('preset') or 'base'} · {run}")
    lines = [head]
    k = key_line(test, s)
    if k:
        lines.append(k)
    if compact:
        return [lines[0]] + ([lines[1].splitlines()[0]] if len(lines) > 1 else [])
    robots = m.get("robots") or {}
    who = [s["robot"]] if s.get("robot") in robots else [r for r, v in robots.items() if v.get("seen_frac")]
    if test == "sim_eval":
        who = []
    for rid in who[:2]:
        lines.append(robot_line(rid, robots[rid]))
    probs = []
    for key in ("estop", "imu", "hold", "error"):
        if s.get(key):
            probs.append(f"{key} {short(json.dumps(s[key]) if not isinstance(s[key], str) else s[key], 100)}")
    v = s.get("video") or {}
    if v.get("error"):
        probs.append(f"video {short(v['error'], 60)}")
    if m.get("loop_overruns"):
        probs.append(f"loop overruns {m['loop_overruns']}")
    if probs:
        lines.append("! " + "; ".join(probs))
    lines.append(f"dir {run_dir or 'fc/runs/' + str(run)}")
    return lines[:6]


def robot_status_line(rid: str, st: dict) -> list[str]:
    """One robot's part of /state -> its status line (health, link, IMU, latches, stack caps, pose, last robot op),
    then one `warn:` line per stack warning (app.stack_info)."""
    play = ((st.get("play") or {}).get("robots") or {}).get(rid) or {}
    h = play.get("health") or {}
    L = (st.get("link") or {}).get(rid)
    world = st.get("world") or {}
    me = (world.get("robots") or {}).get(rid)
    stk = (st.get("stack") or {}).get(rid) or {}
    est = (st.get("estop") or {}).get(rid)
    op = (st.get("ops") or {}).get(rid)
    parts = [f"{rid}: {str(h.get('level', '?')).upper()} {h.get('text', '')!r}", f"phase {play.get('phase') or '-'}"]
    if st.get("link") is None:
        parts.append("link " + ("sim" if st.get("source") == "sim" else "off"))
    elif not L:
        parts.append("link none")
    else:
        conn = "" if L.get("connected") else " NOT-CONNECTED"
        parts.append(f"link {L.get('auth')}{conn} p95 {num(L.get('rtt_p95_ms'), 1)}ms loss {pct(L.get('loss'))}"
                     f" ack {num(L.get('ack_age'), 1)}s")
        imu = L.get("imu") or {}
        parts.append(f"imu {imu.get('level') or '-'} {num(imu.get('tilt_deg'), 1)}°")
        if L.get("hold"):
            parts.append(f"hold {L['hold']}")
    if est:
        parts.append(f"ESTOPPED({'confirmed' if est.get('confirmed') else 'UNCONFIRMED'} by {est.get('by')})")
    for key, txt in (("imu_bad", "IMU-BAD"), ("mux_lost", "MUX-LOST")):
        if rid in (st.get(key) or []):
            parts.append(txt)
    parts.append(f"cap {num(stk.get('speed_cap'))} hh {stk.get('heading_hold') or '-'}"
                 + (f" back {num(stk['back_cap'])}" if stk.get("back_cap") is not None else ""))
    parts.append(f"pose {pose_str(me)} {num(me.get('age'), 1)}s" if me else "pose NOT SEEN")
    if op:
        rc = "running" if op.get("running") else f"rc {op.get('rc')}"
        parts.append(f"op {op.get('op')} {rc}")
    out = [" · ".join(parts)]
    for w in stk.get("warn") or []:
        out.append(f"  warn: {short(w, 140)}")
    return out


def calib_word(eye: dict) -> str:
    """ok | NO | unverified (the eye's cal monitor: loaded but not confirmed by floor tags, or suspect)."""
    cal = eye.get("cal") or {}
    if not eye.get("calibrated"):
        return "NO"
    if cal.get("state") == "suspect":
        return f"unverified (suspect: {short(cal.get('why') or '', 60)})"
    return "unverified" if cal.get("state") == "unverified" else "ok"


def fmt_status(st: dict) -> list[str]:
    """/state -> the `status` lines: a header (source, mode, test, preset, loop, ball), the camera line when there is
    an eye, the lines of each active robot, then the estop / down / camera / calibration banners."""
    t = st.get("test")
    tdesc = "-"
    if t:
        tdesc = f"{t.get('name')}{'(' + t['robot'] + ')' if t.get('robot') else ''} {num(t.get('elapsed'), 1)}s" \
                + (f" {t['phase']}" if t.get("phase") else "")
    pr = st.get("preset") or {}
    pname = (pr.get("name") or "base") + ("*" if pr.get("modified") else "")
    stack = " ".join(f"{k}={v}" for k, v in (pr.get("stack") or {}).items())
    lp = st.get("loop") or {}
    ball = (st.get("world") or {}).get("ball")
    bdesc = f"ball ({num(ball.get('x'))},{num(ball.get('y'))}) {num(ball.get('age'), 1)}s" if ball else "ball NOT SEEN"
    eye = st.get("eye")
    paused = bool(eye and eye.get("paused"))
    head = [f"{st.get('source')}{' dry-run-ops' if st.get('dry_run_ops') else ''}"
            + (" CAMERA PAUSED" if paused else ""), f"mode {st.get('mode')}",
            f"test {tdesc}", f"preset {pname}" + (f" [{stack}]" if stack else ""),
            f"loop {num(lp.get('hz'), 1)}Hz ovr {lp.get('overruns')}", bdesc]
    lines = [" · ".join(head)]
    if eye:
        f = st.get("field") or {}
        fdesc = (f" · field {num(f.get('length'))} x {num(f.get('width'))} m ({st.get('field_source') or 'field.json'})"
                 f" mouth {num(f.get('goal_width'))} ball r {num(f.get('ball_radius'), 3)}") if f else ""
        lines.append(("CAMERA PAUSED: picture unchanged for " + num(eye.get("picture_age"), 1) + " s · " if paused else "")
                     + f"eye {num(eye.get('fps'), 1)}fps calib {calib_word(eye)}"
                     f" err {num(eye.get('calib_err_px'))}px{fdesc} · {short(eye.get('message', ''), 80)}")
    for rid in st.get("active") or []:
        lines += robot_status_line(rid, st)
    for b in ((st.get("play") or {}).get("banners") or []):
        if b.get("kind") in ("estop", "down", "camera", "calibration"):
            lines.append(f"  banner: {short(b.get('text'), 140)}")
    return lines


PI_WARN_C, PI_STOP_C = 75.0, 80.0    # RUNBOOK aims < 75 C; fcctl boot refuses to home at 80 C


def pi_line(rid: str, st: dict) -> tuple[str, str | None]:
    """fcctl status JSON -> (one line, failure reason or None). Pure."""
    t = st.get("temp_c")
    thr = st.get("throttled")
    flag = " HOT" if isinstance(t, (int, float)) and t >= PI_WARN_C else ""
    thr_txt = f" throttled {thr}" + (" (!)" if thr not in (None, "0x0") else "") if thr is not None else ""
    load = st.get("load") or []
    br = (st.get("bridge") or {}).get("alive")
    parts = [f"PI {rid}: {num(t, 1)} C{flag}{thr_txt}", f"load {num(load[0], 2) if load else '-'}",
             f"phase {st.get('phase') or '-'}", f"bridge {'up' if br else 'down' if br is False else '-'}",
             f"cap {num(st.get('speed_cap'))}" + (f" back {num(st['back_cap'])}" if st.get("back_cap") is not None else "")
             + f" liedown {st.get('liedown')}"]
    if st.get("lean") is not None:
        parts.append(f"lean {st.get('lean')} camera {'on' if st.get('camera') else 'off'}")
    if st.get("estopped"):
        parts.append(f"ESTOPPED({(st.get('estop') or {}).get('reason')})")
    why = None
    if not isinstance(t, (int, float)):
        why = "no temperature in fcctl status"
    elif t >= PI_STOP_C:
        why = f"Pi at {t:g} C (>= {PI_STOP_C:g}): let it cool"
    return " · ".join(parts), why


def pi_heat_line(st: dict) -> str | None:
    """fcctl status "heat" (robot/heat.py) -> one line: governor/MHz, fan, top processes. Pure."""
    h = st.get("heat")
    if not isinstance(h, dict):
        return None
    cpu, fan = h.get("cpu") or {}, h.get("fan") or {}
    parts = [f"cpu {cpu.get('governor') or '-'} {num(cpu.get('cur_mhz'))}/{num(cpu.get('max_mhz'))} MHz"]
    if fan:
        parts.append(f"fan {num(fan.get('state'))}/{num(fan.get('max_state'))} {num(fan.get('rpm'))} rpm")
    top = ", ".join(f"{p.get('cmd')} {num(p.get('pct'), 1)}%" for p in (h.get("top") or [])[:5])
    parts.append(f"top {top or '-'}")
    return "  " + " · ".join(parts)


def progress_line(obj: dict) -> str:
    """One fcctl JSON progress line (ready, getup and down stream them) -> one indented text line."""
    el = obj.get("elapsed")
    el = f"{el:6.1f}s" if isinstance(el, (int, float)) else "      -"
    bad = " FAIL" if obj.get("ok") is False else ""
    extra = "".join(f" [{k} {short(obj[k], 60)}]" for k in ("action", "at", "next", "speed_cap", "back_cap", "heading_hold", "stack")
                    if obj.get(k) not in (None, ""))
    return f"  {el} {obj.get('phase', '?')}{bad}: {short(obj.get('msg') or obj.get('error') or '', 140)}{extra}"


def json_lines(text: str) -> list[tuple[str, dict]]:
    """The lines of `text` that are JSON objects, as (raw line, object). A robot op's output mixes fcctl's JSON lines
    with plain text: everything else is skipped."""
    out = []
    for raw in (text or "").splitlines():
        try:
            obj = json.loads(raw)
        except ValueError:
            continue
        if isinstance(obj, dict):
            out.append((raw, obj))
    return out


def parse_pause(argv: list[str]) -> tuple[float, str]:
    """pause [N] message -> (N seconds for --no-pause, message)."""
    secs = 0.0
    if argv and _is_num(argv[0]):
        secs, argv = float(argv[0]), argv[1:]
    return secs, " ".join(argv) or "paused"


def _is_num(s: str) -> bool:
    try:
        float(s)
        return True
    except ValueError:
        return False


def parse_batch(text: str) -> list[tuple[int, list[str]]]:
    """Batch file text -> [(1-based line number, argv)]. Blank lines and `#` comments (a whole line or the end of
    one) are dropped; quoting as in a shell (shlex). Raises Usage with the line number on a bad quote."""
    out = []
    for i, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        try:
            argv = shlex.split(s, comments=True)
        except ValueError as e:
            raise Usage(f"line {i}: {e}")
        if argv:
            out.append((i, argv))
    return out


RTT_WARN_MS, RTT_FAIL_MS = 120.0, 250.0     # = play.RTT_WARN_MS / RTT_FAIL_MS (ctl stays stdlib-only); why: play.py
# Link loss over the last ~7 s of packets (a fraction). Measured on real Wi-Fi: 0.0007-0.002 while playing well, so a
# limit of 0 failed on one dropped packet. At 30 Hz 2 % is under one lost command per second (the bridge holds the
# last one for 0.25 s); a broken link shows 5 % and more.
LOSS_MAX = 0.02


def check_robot(st: dict, rid: str, ball: bool = False, yaw: float | None = None, fps: float = 15.0,
                calib: float = 1.5, rtt: float = RTT_FAIL_MS, loss: float = LOSS_MAX, yaw_tol: float = 20.0,
                rtt_warn: float = RTT_WARN_MS) -> tuple[bool, list[str]]:
    """RUNBOOK setup gates -> (ok, notes). Camera/link gates apply only when that part exists. Link RTT p95: fails
    above `rtt`, a warning note (still a pass) above `rtt_warn`."""
    bad, good, warn = [], [], []
    if rid not in (st.get("active") or []):
        return False, [f"{rid} not active ({st.get('active')})"]
    if rid in (st.get("estop") or {}):
        bad.append("E-STOPPED (ready re-arms)")
    for key in ("imu_bad", "mux_lost"):
        if rid in (st.get(key) or []):
            bad.append(key)
    w = st.get("world") or {}
    me = (w.get("robots") or {}).get(rid)
    stale = float((st.get("params") or {}).get("stale_stop_s", 0.5))
    if not me or (me.get("age") or 0) > stale:
        bad.append("robot not seen by the camera")
    else:
        good.append(f"seen {num(me.get('age'), 2)}s")
        if yaw is not None and st.get("source") == "sim":   # the yaw gate checks the camera's tag yaw vs a placed robot
            good.append(f"yaw {deg(me.get('yaw'))}° (sim: not gated)")
        elif yaw is not None:
            err = (math.degrees(me.get("yaw") or 0) - yaw + 180) % 360 - 180
            (good if abs(err) <= yaw_tol else bad).append(f"yaw {deg(me.get('yaw'))}° (want {num(yaw)}±{num(yaw_tol)})")
    if ball:
        b = w.get("ball")
        (good if b and (b.get("age") or 0) <= 1.0 else bad).append(
            f"ball ({num(b.get('x'))},{num(b.get('y'))})" if b else "ball not seen")
    eye = st.get("eye")
    if eye:
        (good if (eye.get("fps") or 0) >= fps else bad).append(f"eye {num(eye.get('fps'), 1)}fps (min {num(fps)})")
        ce = eye.get("calib_err_px")
        if not eye.get("calibrated"):
            bad.append("camera not calibrated (corner tags?)")
        else:
            (good if ce is not None and ce < calib else bad).append(f"calib {num(ce)}px (max {num(calib)})")
    if st.get("link") is not None:
        L = (st.get("link") or {}).get(rid) or {}
        (good if L.get("auth") == "ok" else bad).append(f"auth {L.get('auth')}")
        (good if L.get("connected") else bad).append("connected" if L.get("connected") else "NOT connected (bridge up?)")
        p95 = L.get("rtt_p95_ms")
        if p95 is None or p95 > rtt:
            bad.append(f"p95 {num(p95, 1)}ms (max {num(rtt)})")
        elif p95 > rtt_warn:
            warn.append(f"p95 {num(p95, 1)}ms (slow: over {num(rtt_warn)}, fails over {num(rtt)})")
        else:
            good.append(f"p95 {num(p95, 1)}ms (max {num(rtt)})")
        lo = L.get("loss")
        (good if lo is not None and lo <= loss else bad).append(f"loss {pct(lo)} (max {pct(loss)})")
        lvl = (L.get("imu") or {}).get("level")
        (bad if lvl == "bad" else good).append(f"imu {lvl or '-'}")
    return not bad, ((["bad: " + "; ".join(bad)] if bad else []) + (["warn: " + "; ".join(warn)] if warn else [])
                     + (["ok: " + ", ".join(good)] if good else []))


# ---------------------------------------------------------------------------------------
# HTTP client
# ---------------------------------------------------------------------------------------
class Client:
    """JSON over HTTP to the running app, one request at a time. Not thread safe (post() swaps self.timeout for the
    length of a call); ctl has one thread."""

    def __init__(self, url: str = DEFAULT_URL, timeout: float = 8.0):
        self.url, self.timeout = url.rstrip("/"), timeout

    def _open(self, req):
        """Send, return the decoded JSON reply. An HTTP error with a JSON body is returned like a normal reply (the
        app answers a refused POST with {"ok": false, ...} and a 4xx status). Any other HTTP error, and an app that
        does not answer, raise Fail."""
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read() or b"null")
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read())
            except ValueError:
                raise Fail(f"HTTP {e.code} from {req.full_url}")
        except (urllib.error.URLError, OSError) as e:
            raise Fail(f"app not reachable at {self.url} ({getattr(e, 'reason', e)}): start it with fc/run.sh")

    def get(self, path: str):
        return self._open(urllib.request.Request(self.url + path))

    def post(self, path: str, body: dict, timeout: float | None = None) -> dict:
        """POST a JSON object (the app refuses every other content type). `timeout` (s) replaces the default for this
        call only. Always a dict: a reply that is not a JSON object becomes {"ok": False, "error": ...}."""
        req = urllib.request.Request(self.url + path, json.dumps(body).encode(), {"Content-Type": "application/json"})
        old, self.timeout = self.timeout, timeout or self.timeout
        try:
            res = self._open(req)
        finally:
            self.timeout = old
        return res if isinstance(res, dict) else {"ok": False, "error": f"bad reply {res!r}"}

    def state(self) -> dict:
        """GET /state: the app's whole state (App.state), where nearly everything ctl prints comes from."""
        return self.get("/state")


# ---------------------------------------------------------------------------------------
# commands
# ---------------------------------------------------------------------------------------
# Every cmd_* takes (client, parsed arguments) and prints its result with say(). Failure is an exception (Fail,
# HealthStop, Usage) that main() turns into the exit code. Only cmd_test returns a value: the run summary, which
# run_batch reads.
def say(*lines: str) -> None:
    """Print lines, each flushed at once, so piped or captured output shows progress as it happens."""
    for x in lines:
        print(x, flush=True)


def need_ok(res: dict, what: str) -> dict:
    """`res` if the app said ok, else Fail with the app's error text."""
    if not res.get("ok"):
        raise Fail(f"{what}: {res.get('error') or res.get('errors') or res}")
    return res


def cmd_status(c: Client, a) -> None:
    say(*fmt_status(c.state()))


def cmd_check(c: Client, a) -> None:
    """`check`: the RUNBOOK gates for one robot from a single /state read (check_robot). Fail if any gate is bad."""
    ok, notes = check_robot(c.state(), a.robot, ball=a.ball, yaw=a.yaw, fps=a.fps, calib=a.calib, rtt=a.rtt,
                            loss=a.loss, rtt_warn=a.rtt_warn)
    say(f"CHECK {a.robot} {'PASS' if ok else 'FAIL'}: " + " | ".join(notes))
    if not ok:
        raise Fail(f"check {a.robot} failed")


def cmd_preset(c: Client, a) -> None:
    load_preset(c, a.name)


def load_preset(c: Client, name: str) -> None:
    """Load a preset in the app (`base` = back to params.json + defaults). Fail if the app refused, and also if it
    loaded the preset but rejected some of its keys (the accepted ones are applied)."""
    res = c.post("/preset", {"op": "base"} if name == "base" else {"op": "load", "name": name})
    need_ok(res, f"preset {name}")
    if name == "base":
        say("preset base (params.json + defaults)")
        return
    stack = " ".join(f"{k}={v}" for k, v in (res.get("stack") or {}).items())
    say(f"preset {name}: {res.get('applied')} keys" + (f", stack {stack}" if stack else ""))
    if res.get("errors"):
        raise Fail(f"preset {name} loaded with rejected keys: {'; '.join(res['errors'])}")


def cmd_set(c: Client, a) -> None:
    """`set`: change live params. The app applies the valid keys even when it rejects others; any rejection is a
    Fail."""
    kv = parse_kv(a.pairs)
    if not kv:
        raise Usage("set key=val ...")
    res = c.post("/params", kv)
    applied = " ".join(f"{k}={v}" for k, v in (res.get("applied") or {}).items())
    say(f"set {applied or '(nothing)'}" + (f"; rejected: {'; '.join(res['errors'])}" if res.get("errors") else ""))
    if res.get("errors"):
        raise Fail("some params were rejected")


def cmd_ops(c: Client, a) -> None:
    """`ops`: the app's operation list (GET /api/ops) with what is enabled right now (`avail` of the lite /state).
    One line per op: name, key, on / off, parameters ([optional]), and why it is off."""
    m, avail = c.get("/api/ops"), (c.get("/state?lite=1") or {}).get("avail", {})
    if a.json:
        print(json.dumps({"version": m.get("version"), "ops": m.get("ops"), "avail": avail}, indent=1))
        return
    for o in m.get("ops", []):
        av = avail.get(o["name"], {"enabled": True})
        ps = " ".join(("" if p["required"] else "[") + k + "=" + ("|".join(x if isinstance(x, str) else json.dumps(x) for x in p["choices"]) if "choices" in p
                      else p["type"]) + ("" if p["required"] else "]") for k, p in o["params"].items())
        why = "" if av.get("enabled") else f"  ({av.get('reason')})"
        print(f"{o['name']:<17} {o['key'] or '':<6} {'on ' if av.get('enabled') else 'off'} {ps}{why}")


SLOW_OPS = {"eye.recalibrate": 20.0}   # ops that block longer than the client's default timeout (s)


def cmd_op(c: Client, a) -> None:
    """`op`: run one named operation (POST /api/op) and print the reply as one JSON line. Fail if it was refused."""
    res = c.post("/api/op", {"op": a.name, "args": parse_kv(a.pairs)}, timeout=SLOW_OPS.get(a.name))
    print(json.dumps(res, separators=(",", ":")))
    if not res.get("ok"):
        raise Fail(f"{a.name}: {res.get('code')}: {res.get('error')}")


def cmd_stop(c: Client, a) -> None:
    """`stop`: the app sends zero speed to every robot at once (App.stop). A running test ends as "stopped"; a
    running match pauses instead (score kept). Not the E-STOP: legs stay on."""
    need_ok(c.post("/action", {"action": "stop"}), "stop")
    say("STOP sent: zero speed to every robot")


# ---- the match: show warmup / kickoff / go / watch ------------------------------------
SHOW_PHASE = {"kickoff": "KICKOFF: robots walk to their spots", "restart": "PLACE THE BALL", "play": "GO!",
              "paused": "PAUSED", "celebrate": "celebration", "goal": "goal pause", "free_kick": "FREE KICK"}
FK_RESULT_WORDS = {"goal": "GOAL", "saved": "SAVED", "missed": "no goal", "unclear": "not clear (ball lost)",
                   "failed": "kick did not happen", "abandoned": "abandoned (a robot dropped out)"}


def free_kick_lines(prev: dict, fk: dict) -> list[str]:
    """`show watch` lines for the free kick: its stages, what it waits for, and the result once."""
    out, k, g = [], str(fk.get("kicker")).upper(), str(fk.get("goalie")).upper()
    st = fk.get("stage")
    if st != prev.get("fk_stage"):
        prev["fk_stage"], prev["digit"] = st, None
        line = {"walk": f"  {k} walks to the free-kick spot, {g} in goal",
                "place": f"  PLACE THE BALL at {k}'s {fk.get('foot')} paw",
                "kick": f"  {k} KICKS"}.get(st)
        if line:
            out.append(line)
    res = fk.get("result")
    if res and prev.get("fk_result") != res:
        prev["fk_result"] = res
        win = fk.get("winner")
        out.append(f"FREE KICK: {FK_RESULT_WORDS.get(res, res)}"
                   + (f"  {str(win).upper()} gets the first ball" if win else "  normal kickoff")
                   + (f" ({fk.get('why')})" if fk.get("why") else ""))
    return out


BIG = {3: "  ###\n    #\n  ###\n    #\n  ###", 2: "  ###\n    #\n  ###\n  #\n  ###", 1: "   #\n  ##\n   #\n   #\n  ###"}


def show_lines(prev: dict, flow: dict | None, last: dict | None) -> list[str]:
    """New lines for `show watch` from one /state poll. prev carries what was already printed (mutated)."""
    out = []
    if flow is None:
        if prev.get("phase") and last and not prev.get("ended"):
            sc = last.get("score") or {}
            prev["ended"] = True
            out.append(f"{'FULL TIME' if last.get('result') == 'full_time' else 'END (' + str(last.get('result')) + ')'}"
                       f"  BLUE {sc.get('blue', 0)} - {sc.get('red', 0)} RED")
        return out
    ph, sc = flow.get("phase"), flow.get("score") or {}
    goals = flow.get("goals") or []
    n = goals[-1]["n"] if goals else 0
    if n > prev.get("goals", 0):
        g = goals[-1]
        out.append(f"GOAL {str(g.get('team')).upper()}  BLUE {sc.get('blue', 0)} - {sc.get('red', 0)} RED"
                   f"  ({clock_str(g.get('clock'))} played)")
        prev["goals"] = n
    if ph != prev.get("phase"):
        prev["phase"], prev["digit"] = ph, None
        if ph == "play":
            out.append(f"GO!  {clock_str(flow.get('clock_left'))} left")
        elif ph != "countdown":
            out.append(SHOW_PHASE.get(ph, ph))
    fk = flow.get("free_kick")
    if isinstance(fk, dict) and (ph == "free_kick" or fk.get("result")):
        out += free_kick_lines(prev, fk)
    fb = flow.get("first_ball")
    if isinstance(fb, dict) and not prev.get("first_ball"):
        prev["first_ball"] = True
        out.append(f"  {str(fb.get('winner')).upper()} has the first ball: {str(fb.get('loser')).upper()} waits")
    if ph in ("kickoff", "free_kick"):
        w = ", ".join(flow.get("waiting") or [])
        if ph == "free_kick":            # "(6 cm off)" changes every few ticks: one line per thing waited for
            w = re.sub(r" \([^)]*\)", "", w)
        if w and w != prev.get("waiting"):
            out.append(f"  waiting for {w}")
        prev["waiting"] = w
    if ph in ("countdown", "free_kick") and isinstance(flow.get("countdown_left"), (int, float)):
        d = max(1, math.ceil(flow["countdown_left"] - 1e-6))
        if d != prev.get("digit") and d <= 9:
            prev["digit"] = d
            out.append(BIG.get(d, f"  {d}"))
    return out


def clock_str(sec) -> str:
    """Seconds -> 'm:ss' ('-' if not a number)."""
    if not isinstance(sec, (int, float)):
        return "-"
    s = max(0, int(round(sec)))
    return f"{s // 60}:{s % 60:02d}"


def watch_match(c: Client, timeout: float = 3600.0) -> dict | None:
    """Follow the running match: poll the lite /state about 5 times a second, print what changed (show_lines). Returns
    the app's last_match once it has ended, None after `timeout` s. Fail if no match is running at the start.
    Ctrl-C only stops the watching (re-raised, exit 130): nothing is sent to the app."""
    prev: dict = {}
    end = time.monotonic() + timeout
    try:
        while time.monotonic() < end:
            st = c.get("/state?lite=1") or {}
            play = st.get("play") or {}
            flow, last = play.get("flow"), play.get("last_match")
            if flow is None and not prev.get("phase"):
                raise Fail("no match running: show kickoff")
            for line in show_lines(prev, flow, last):
                say(line)
            if prev.get("ended"):
                return last
            time.sleep(0.2)
    except KeyboardInterrupt:
        say("stopped watching (the match goes on; Space on the Play screen stops it)")
        raise
    return None


def cmd_show(c: Client, a) -> None:
    """`show warmup | kickoff | go | watch`: the demo's ops (show.warmup, match.kickoff, match.start_now) by name.
    warmup --wait follows it step by step and raises HealthStop if it ended by a health stop; kickoff --wait and
    watch follow the match (watch_match)."""
    kv = parse_kv(a.pairs)
    if a.what == "warmup":
        res = c.post("/api/op", {"op": "show.warmup", "args": kv})
        need_ok(res, "show warmup")
        if res.get("finishing"):
            say("warm-up ending: robots walk to their kickoff spots")
        else:
            say(f"warm-up started ({', '.join(res.get('robots') or [])}): `show warmup` again (or W) ends it at the spots")
        if not a.wait:
            return
        last = None
        while True:
            st = c.get("/state?lite=1") or {}
            t = st.get("test") or {}
            if t.get("name") != "warmup":
                s = st.get("last_summary") or {}
                say(f"warm-up {s.get('result', 'ended')}: loops {s.get('loops')}, recentres {s.get('recentres')}")
                if is_health_stop(s):
                    raise HealthStop(f"warm-up ended {s.get('result')}")
                return
            line = " | ".join(f"{rid} {step}" for rid, step in sorted((t.get("steps") or {}).items()))
            if line and line != last:
                say(f"  {line}")
                last = line
            time.sleep(POLL_S)
    if a.what == "kickoff":
        need_ok(c.post("/api/op", {"op": "match.kickoff", "args": {}}), "show kickoff")
        say("kickoff: robots walk to their spots; the countdown starts when they are there and the ball is at the centre")
        if a.wait:
            watch_match(c)
        return
    if a.what == "go":
        need_ok(c.post("/api/op", {"op": "match.start_now", "args": {}}), "show go")
        say("override: countdown starts now")
        return
    watch_match(c)


# ---- robot stops and robot ops: all through the app, never straight to a robot ---------
def cmd_estop(c: Client, a) -> None:
    """`estop`: ask the app for an E-STOP (App.estop: signed e-stop packets first, legs off, latched until Ready /
    Get up) and report whether each robot confirmed it. `all` = every active robot; the app also stops everyone
    for an id that is not an active robot. Fail if a robot has not confirmed in time: the operator must act."""
    target = None if a.robot == "all" else a.robot
    res = need_ok(c.post("/action", {"action": "estop", "robot": target}), "estop")
    robots = res.get("robots") or []
    # 3.5 s: just past the 3 s the app keeps resending the e-stop packet until an ack confirms it (app.ESTOP_RESEND_S)
    end, st = time.monotonic() + 3.5, {}
    while True:
        st = c.state()
        es = st.get("estop") or {}
        if all((es.get(r) or {}).get("confirmed") for r in robots) or time.monotonic() > end:
            break
        time.sleep(0.1)
    es, bad = st.get("estop") or {}, []
    for r in robots:
        e = es.get(r) or {}
        ok = bool(e.get("confirmed"))
        say(f"E-STOP {r}: {'confirmed' if ok else 'NOT CONFIRMED'} · {short(e.get('text', ''), 120)}")
        if not ok:
            bad.append(r)
    if bad:
        raise Fail(f"E-STOP not confirmed by {', '.join(bad)}: E-STOP again, or lift and tilt it, or its power switch")


def cmd_pi(c: Client, a) -> None:
    """`pi`: one fcctl status on the robot's Pi (through the app, over ssh) -> temperature / load / phase line and the
    heat line. Fail if the status did not run, has no temperature, or the Pi is at PI_STOP_C or hotter."""
    rid = a.robot
    mode = robot_ops_mode(c.state())
    if mode == "sim":
        say(f"sim: no robot ops (app without --dry-run-ops); pi {rid} skipped")
        return
    op = run_op(c, rid, {"op": "status"}, 90)
    if is_dry(op):
        say(f"PI {rid} (dry run: nothing ran)")
        return
    st = next((o for _, o in reversed(json_lines(op.get("out", ""))) if "phase" in o), None)
    if op.get("rc") != 0 or st is None:
        raise Fail(f"pi {rid}: fcctl status failed (rc {op.get('rc')}): {op_error(op)}")
    line, why = pi_line(rid, st)
    say(line)
    heat = pi_heat_line(st)
    if heat:
        say(heat)
    if why:
        raise Fail(f"pi {rid}: {why}")


def robot_ops_mode(st: dict) -> str:
    """'real' | 'dry' | 'sim' (sim without --dry-run-ops: ops would ssh the real robot, so ctl skips them)."""
    if st.get("dry_run_ops"):
        return "dry"
    return "sim" if st.get("source") == "sim" else "real"


def run_op(c: Client, rid: str, body: dict, timeout: float, stream: bool = False) -> dict:
    """POST /robot, then follow ops[rid] until it ends. Streams fcctl JSON progress lines when asked.
    A read-only status already in flight (the app runs one per robot when the camera source starts) is waited
    for, then the op is sent; any other running op still refuses."""
    res = c.post("/robot", {"robot": rid, **body})
    end = time.monotonic() + STATUS_WAIT_S
    while not res.get("ok") and "still running" in str(res.get("error")) and time.monotonic() < end:
        cur = (c.state().get("ops") or {}).get(rid) or {}
        if cur.get("op") != "status":
            break
        if cur.get("running"):
            time.sleep(0.3)
            continue
        res = c.post("/robot", {"robot": rid, **body})
    res = need_ok(res, f"{body.get('op')} {rid}")
    # this op is told from a later one by its seq, not its cmd text: the app rewrites cmd when the robots.json host
    # does not answer and it goes via a fallback host (app._ssh_via), and every command here then "was replaced"
    seq, printed, end = res.get("seq"), set(), time.monotonic() + timeout
    while True:
        op = (c.state().get("ops") or {}).get(rid)
        if not op or op.get("seq") != seq:
            raise Fail(f"{body.get('op')} {rid}: replaced by another op ({(op or {}).get('op')})")
        if stream:
            for raw, obj in json_lines(op.get("out", "")):
                if raw not in printed:
                    printed.add(raw)
                    say(progress_line(obj))
        if not op.get("running"):
            return op
        if time.monotonic() > end:
            raise Fail(f"{body.get('op')} {rid}: no end after {timeout:.0f} s (still running on the app; see status)")
        time.sleep(0.3)


def op_error(op: dict) -> str:
    """The best one-line reason a finished robot op failed: the app's parsed progress line, else the last fcctl JSON
    line with ok false, else the last plain output line, else the return code."""
    prog = op.get("progress") or next((o for _, o in reversed(json_lines(op.get("out", ""))) if o.get("ok") is False), {})
    err = prog.get("error") or prog.get("msg")
    if not err:
        plain = [x for x in (op.get("out") or "").splitlines() if x.strip() and not x.lstrip().startswith("{")]
        err = plain[-1] if plain else f"rc {op.get('rc')}"
    return short(err, 200)


def is_dry(op: dict) -> bool:
    """True if the app runs with --dry-run-ops: the op printed its command ("DRY-RUN: ...") and a pretend robot's
    progress (app._dry_robot); nothing reached a robot."""
    return (op.get("out") or "").lstrip().startswith("DRY-RUN") or (op.get("cmd") or "").startswith("echo DRY-RUN")


def cmd_ready(c: Client, a) -> None:
    """`ready`: fcctl ready through the app: stand the robot and re-arm an e-stop latch, or with --home start the
    stack, which HOMES the legs (robot on the stand).

    The guards before the op, on a real robot: bridge acks mean the stack runs; otherwise fcctl status gives the
    phase. Without --home a robot whose stack is not running is refused (ready would home it on the floor). With
    --home a running stack is refused (ready would stand it, not home it). Then one op with confirm=true, progress
    streamed. After it: an end at `homed` is fine (move the robot to the floor, ready again); any other end but
    `ready`, or a stack running other caps than asked, is a Fail.
    Sim: no robot op, only the sim's e-stop latch is cleared. Dry run: the guards are skipped, the app pretends."""
    rid = a.robot
    if a.preset:
        load_preset(c, a.preset)
    st = c.state()
    mode = robot_ops_mode(st)
    if mode == "sim":
        if rid in (st.get("estop") or {}):
            need_ok(c.post("/action", {"action": "estop_clear", "robot": rid}), "estop_clear")
            say(f"sim: no robot ops (app without --dry-run-ops); e-stop latch on {rid} cleared (stands in for Ready)")
        else:
            say(f"sim: no robot ops (app without --dry-run-ops); {rid} needs no Ready")
        return
    if mode == "real":
        L = (st.get("link") or {}).get(rid) or {}
        phase = "acking" if L.get("connected") else None   # bridge acks = stack running: ready cannot home
        if phase is None:               # otherwise ask fcctl
            op = run_op(c, rid, {"op": "status"}, 90)
            # read the phase from the op's own output: the app parses robot_status just after running=False
            phase = next((o.get("phase") for _, o in reversed(json_lines(op.get("out", ""))) if "phase" in o), None)
            say(f"  status: phase {phase or 'unknown'} (rc {op.get('rc')})")
            if phase not in READY_PHASES and not a.home:
                raise Fail(f"{rid} phase {phase or 'unknown'}: ready would START the stack and HOME the legs."
                           " Robot on the stand? Then rerun with --home")
        if a.home and (phase == "acking" or phase in READY_PHASES):
            # fcctl ready on a running stack re-arms and STANDS: --home asked for homing, so never stand instead
            raise Fail(f"{rid} stack alive ({'bridge acking' if phase == 'acking' else 'phase ' + phase}): ready"
                       f" --home would re-arm and STAND, not home. Run `down {rid}` first to re-home")
    timeout = 330   # s; the app gives up on a ready after 300 (app.OP_TIMEOUT_S), so its own result comes first
    pov = {"on": {"pov": True}, "off": {"pov": False}}.get(a.pov or "", {})   # default: on if robots.json has cam_url
    back = {"back_cap": a.back_cap} if a.back_cap is not None else {}
    # home only with --home: otherwise fcctl ready --no-home refuses if the stack died since the check above
    op = run_op(c, rid, {"op": "ready", "confirm": True, "home": bool(a.home), **pov, **back}, timeout, stream=True)
    if is_dry(op):
        say(f"  dry-run: {short(op.get('out') or op.get('cmd'), 400)}")
        say(f"READY {rid} (dry run: nothing ran)")
        return
    if op.get("rc") != 0:
        raise Fail(f"ready {rid} failed (rc {op.get('rc')}): {op_error(op)}")
    lines = [o for _, o in json_lines(op.get("out", ""))]
    last = lines[-1] if lines else (op.get("progress") or {})
    cap = next((o["speed_cap"] for o in reversed(lines) if "speed_cap" in o), None)
    hh = next((o["heading_hold"] for o in reversed(lines) if "heading_hold" in o), None)
    bc = next((o["back_cap"] for o in reversed(lines) if "back_cap" in o), None)
    phase = last.get("phase")
    if phase == "homed":
        say(f"HOMED {rid}: move it to the floor, then `ready {rid}` again")
        return
    want = (c.state().get("preset") or {}).get("stack") or {}
    say(f"{str(phase).upper()} {rid} · cap {num(cap)} hh {hh or '-'}" + (f" back {num(bc)}" if bc is not None else ""))
    if "speed_cap" in want and cap is not None and abs(float(cap) - float(want["speed_cap"])) > 1e-6:
        raise Fail(f"preset wants speed_cap {want['speed_cap']} but the stack runs {cap}: down, then ready --home")
    want_back = a.back_cap if a.back_cap is not None else want.get("back_cap")
    if want_back is not None and bc is not None and abs(float(bc) - float(want_back)) > 1e-6:
        raise Fail(f"asked for back_cap {want_back} but the stack runs {bc}: down, then ready --home --back-cap")
    if phase != "ready":
        raise Fail(f"ready {rid} ended at phase {phase!r}, not ready")


def cmd_getup(c: Client, a) -> None:
    """A fallen / e-stopped robot back into play without homing (fcctl getup): robot on its belly or feet first."""
    rid = a.robot
    st = c.state()
    mode = robot_ops_mode(st)
    if mode == "sim":
        if rid in (st.get("estop") or {}):
            need_ok(c.post("/api/op", {"op": "estop.clear", "args": {"robot": rid}}), "estop.clear")
            say(f"sim: no robot ops (app without --dry-run-ops); e-stop latch on {rid} cleared (stands in for Get up)")
        else:
            say(f"sim: no robot ops (app without --dry-run-ops); {rid} needs no Get up")
        return
    op = run_op(c, rid, {"op": "getup", "confirm": True}, 150, stream=True)
    if is_dry(op):
        say(f"  dry-run: {short(op.get('out') or op.get('cmd'), 400)}")
        say(f"GOT UP {rid} (dry run: nothing ran)")
        return
    lines = [o for _, o in json_lines(op.get("out", ""))]
    last = lines[-1] if lines else (op.get("progress") or {})
    if op.get("rc") != 0:
        at = last.get("at")
        hint = {"stack": " (robot on the stand, then `ready --home`)", "upright": " (set it on its belly or feet, then getup)",
                "imu_fault": " (check the IMU, then `ready`)"}.get(at, "")
        raise Fail(f"getup {rid} failed (rc {op.get('rc')}): {op_error(op)}{hint}")
    if last.get("phase") != "ready":
        raise Fail(f"getup {rid} ended at phase {last.get('phase')!r}, not ready")
    say(f"UP {rid}: ready, rejoining play")


def cmd_down(c: Client, a) -> None:
    """`down`: zero speed first (ends a running test), then fcctl down through the app: the robot lies down and the
    stack stops (--keep-stack: stays homed). Never sends --force (the app has no such argument). A failed down may
    leave the robot standing: Fail says so. A lie-down cut short by an E-STOP is a HealthStop."""
    rid = a.robot
    st = c.state()
    if robot_ops_mode(st) == "sim":
        say(f"sim: no robot ops (app without --dry-run-ops); down {rid} skipped")
        return
    body = {"op": "down", **({"keep_stack": True} if a.keep_stack else {})}
    c.post("/action", {"action": "stop"})       # zero speed (ends a running test) before it lies down
    op = run_op(c, rid, body, 120, stream=True)
    if is_dry(op):
        say(f"  dry-run: {short(op.get('out') or op.get('cmd'), 400)}")
        say(f"DOWN {rid} (dry run: nothing ran)")
        return
    if op.get("rc") != 0:
        raise Fail(f"DOWN FAILED {rid} (rc {op.get('rc')}): still standing? hold the robot, then E-STOP: {op_error(op)}")
    last = (json_lines(op.get("out", "")) or [("", {})])[-1][1]
    say(f"DOWN {rid} · stack {last.get('stack') or ('kept' if a.keep_stack else 'stopped')}"
        + (f" · lowering ABORTED by E-STOP ({last['aborted']}): legs off, latched" if last.get("aborted") else ""))
    if last.get("aborted"):   # the operator cut the lie-down short: stop a batch here
        raise HealthStop(f"down {rid}: lowering aborted by E-STOP ({last['aborted']}); Ready --confirm re-arms")


# ---- tests and teleop ------------------------------------------------------------------
def wait_seen(c: Client, rid: str | None, st: dict | None = None, timeout: float | None = None) -> bool:
    """Wait until the camera sees the robot (fresh observation), so a test does not start inside a tag dropout."""
    end = time.monotonic() + (SEEN_WAIT_S if timeout is None else timeout)
    while True:
        me = (((st or {}).get("world") or {}).get("robots") or {}).get(rid)
        if me and (me.get("age") or 0) <= SEEN_MAX_AGE_S:
            return True
        if time.monotonic() > end:
            return False
        time.sleep(0.1)
        st = c.state()


def wait_summary(c: Client, run: str, st: dict | None = None, wait_s: float = 4.0) -> dict | None:
    """The finished run's summary: the app's last_summary, else summary.json (written on a side thread)."""
    end = time.monotonic() + wait_s
    while True:
        ls = (st or {}).get("last_summary") or {}
        if ls.get("run") == run:
            return ls
        try:
            s = c.get(f"/runs/{run}/summary.json")
        except Fail as e:   # 404 until the side thread has written it: keep polling
            if not str(e).startswith("HTTP 404"):
                raise
            s = None
        if isinstance(s, dict) and s.get("result"):
            return {"run": run, **s}
        if time.monotonic() > end:
            return None
        time.sleep(0.2)
        st = c.state()


def test_timeout(name: str, params: dict, kv: dict | None = None) -> float:
    """How long `test --wait` waits (s) before it sends STOP, unless --timeout says: the test's own length from the
    live params plus slack. autoplay: its minutes + 30 s, or no limit with minutes=0 (until stop). Anything else
    (sim_eval): 900."""
    p = lambda k, d: float(params.get(k, d))  # noqa: E731
    if name == "autoplay":
        m = (kv or {}).get("minutes", 10)
        return float(m) * 60 + 30 if isinstance(m, (int, float)) and m > 0 else float("inf")
    if name in ("push_ball", "goalie", "goto"):
        return p("test_timeout_s", 45) + 15
    if name == "match":
        return p("match_s", 300) + 30
    if name == "step":
        return 0.7 + p("step_s", 2) + p("step_settle_s", 1.5) + 15
    if name == "deadman":
        return 0.5 + p("deadman_drive_s", 2) + p("deadman_mute_s", 2) + 15
    return 900


def cmd_test(c: Client, a) -> None:
    """`test`: start a test in the app (POST /action); with --wait follow it to its end and print the summary.

    For SEEN_TESTS it first waits for a fresh camera sighting of the robot (wait_seen), else it does not start. While
    waiting: past the timeout it sends STOP and fails; Ctrl-C / SIGTERM also send STOP before leaving. The run has
    ended when /state shows no test or another run_dir. Returns the summary dict (None without --wait); raises
    HealthStop when the result is one that should end a batch."""
    name = test_name(a.name)
    kv = parse_kv(a.pairs)
    if name == "imu_test":
        return imu_test(c, kv)
    if name == "drive":
        raise Usage("use `drive <robot> vx vy wz secs`")
    body = test_body(name, kv)
    st0 = c.state()
    rid = body.get("robot") or (st0.get("active") or [None])[0]
    if name in SEEN_TESTS and not wait_seen(c, rid, st0):
        raise Fail(f"test {name}: {rid} not seen by the camera for {SEEN_WAIT_S:.0f} s; not started")
    res = need_ok(c.post("/action", body), f"test {name}")
    run_dir = res.get("run") or ""
    run = os.path.basename(run_dir)
    if not a.wait:
        say(f"started {name} -> {run}")
        return
    end = time.monotonic() + (a.timeout or test_timeout(name, st0.get("params") or {}, kv))
    last_line = None
    try:
        while True:
            st = c.state()
            t = st.get("test")
            if not t or t.get("run_dir") != run_dir:
                break
            if time.monotonic() > end:
                c.post("/action", {"action": "stop"})
                raise Fail(f"test {name}: no end after {end - time.monotonic():.0f} s; STOP sent")
            if name == "autoplay":
                line = autoplay_line(t)
                if line != last_line:
                    say(line)
                    last_line = line
            time.sleep(POLL_S)
    except KeyboardInterrupt:
        c.post("/action", {"action": "stop"})
        say(f"interrupted: STOP sent ({run})")
        raise
    s = wait_summary(c, run, st)
    say(*fmt_summary(s, run, run_dir))
    if is_health_stop(s):
        raise HealthStop(f"{name} ended {(s or {}).get('result')}")
    return s


def imu_test(c: Client, kv: dict) -> None:
    """`test imu_test`: not an app test but a robot op (fcctl imu-test on the Pi, through the app). Prints the last
    5 lines of its output; Fail on a non-zero return code. Skipped in sim."""
    bad = set(kv) - IMU_KEYS
    if bad:
        raise Usage(f"imu_test takes {sorted(IMU_KEYS)}")
    st = c.state()
    rid = kv.pop("robot", None) or (st.get("active") or ["blue"])[0]
    if robot_ops_mode(st) == "sim":
        say(f"sim: no robot ops (app without --dry-run-ops); imu_test {rid} skipped")
        return
    secs = int(kv.get("seconds", 5))
    op = run_op(c, rid, {"op": "imu_test", **kv, "seconds": secs}, secs + 120)
    tail = [x for x in (op.get("out") or "").splitlines() if x.strip()][-5:]
    say(f"IMU_TEST {rid} rc {op.get('rc')}", *(f"  | {short(x, 160)}" for x in tail))
    if op.get("rc") != 0:
        raise Fail(f"imu_test {rid} failed (rc {op.get('rc')})")


def cmd_drive(c: Client, a) -> None:
    """`drive`: a timed teleop pulse. Starts the app's `drive` test, then sends the speeds every 0.1 s as fractions
    of the live max_vx / max_vy / max_wz (so they are clipped to those), and ALWAYS ends with STOP (finally:),
    also on an error or Ctrl-C. The app zeroes the robot by itself if the updates stop (param teleop_timeout_s).
    If the app refuses an update (the drive run ended under us) the pulse ends early: HealthStop or Fail."""
    rid, secs = a.robot, a.secs
    if not 0 < secs <= 10:
        raise Usage("drive secs in (0, 10]")
    p = c.state().get("params") or {}
    frac, clip = [], []
    for v, k in ((a.vx, "max_vx"), (a.vy, "max_vy"), (a.wz, "max_wz")):
        mx = float(p.get(k) or 0)
        f = 0.0 if v == 0 else (max(-1.0, min(1.0, v / mx)) if mx > 0 else 0.0)
        if v and (mx <= 0 or abs(v) > mx + 1e-9):
            clip.append(f"{k} {num(mx)}")
        frac.append(f)
    res = need_ok(c.post("/action", {"action": "test", "test": "drive", "robot": rid}), f"drive {rid}")
    run_dir = res.get("run") or ""
    run, why = os.path.basename(run_dir), None
    try:
        end = time.monotonic() + secs
        while time.monotonic() < end:
            r = c.post("/action", {"action": "teleop", "robot": rid, "vx": frac[0], "vy": frac[1], "wz": frac[2]})
            if not r.get("ok"):
                why = r.get("error")
                break
            time.sleep(0.1)
    finally:
        c.post("/action", {"action": "stop"})
    s = wait_summary(c, run)
    m = (((s or {}).get("metrics") or {}).get("robots") or {}).get(rid) or {}
    result = (s or {}).get("result")
    say(f"DRIVE {rid} vx {num(a.vx)} vy {num(a.vy)} wz {num(a.wz)} {num(secs, 1)}s"
        + (f" (clipped to {', '.join(clip)})" if clip else "")
        + f": path {num(m.get('path_m'))}m final {pose_str(m.get('final'))} seen {num(m.get('seen_frac'))}"
        f" imu {m.get('imu_worst') or '-'} loss {pct(m.get('loss'))} · {run}")
    if why:
        if result in HEALTH_RESULTS - {"stopped"}:
            raise HealthStop(f"drive ended {result}: {why}")
        raise Fail(f"drive interrupted: {why} (result {result})")


# ---- runs and calibration --------------------------------------------------------------
def cmd_last(c: Client, a) -> None:
    """`last`: the newest n runs (GET /runs, newest first), at most two lines each."""
    runs = c.get("/runs") or []
    if not runs:
        say("no runs")
    for r in runs[: a.n]:
        say(*fmt_summary(r.get("summary"), r.get("name"), compact=True))


def fmt_ballcal(res: dict) -> list[str]:
    """The app's /ballcal reply -> lines: where the colour was sampled (when the reply has a sample), the HSV range,
    and how many ball candidates that range finds now (exactly 1 is the goal)."""
    rng = " ".join(f"[{c['lo']}..{c['hi']}]" for c in res.get("colors") or [])
    out = []
    if res.get("how"):
        out.append(f"ball colour from {res['how']} pixel ({num(res.get('u'), 0)},{num(res.get('v'), 0)}) r {num(res.get('r_px'), 0)}px"
                   f" of {res.get('frame')}, {res.get('n_pixels')} px -> applied live, saved {res.get('saved')}")
    out.append(f"HSV {rng} ({res.get('source')})")
    n = res.get("candidates")
    out.append(f"candidates {n}{' in field' if res.get('in_field_only') else ' (whole frame: not calibrated)'}"
               f" · ball {'SEEN' if res.get('ball_seen') else 'not seen'} · ball_radius {res.get('ball_radius')} m"
               + ("  <- want exactly 1" if n not in (None, 1) else ""))
    return out


def cmd_ballcal(c: Client, a) -> None:
    """`ballcal`: calibrate the ball colour on the live camera frame (at pixel X Y, else auto-find), or --show the
    current range. --k is passed on as the app's `k` (App.ballcal: MAD multiplier)."""
    if a.show:
        body = {"show": True}
    elif a.xy:
        if len(a.xy) != 2:
            raise Usage("ballcal X Y (pixels) or no arguments")
        body = {"x": a.xy[0], "y": a.xy[1], "k": a.k}
    else:
        body = {"k": a.k}
    say(*fmt_ballcal(need_ok(c.post("/ballcal", body), "ballcal")))


def fmt_robotcal(res: dict) -> list[str]:
    """The app's /robotcal reply -> lines: the sample (when the reply has one), the HSV range, board-sized blobs in
    the field (exactly 1 is the goal) and the eye's fix counters by source."""
    rng = " ".join(f"[{c['lo']}..{c['hi']}]" for c in res.get("colors") or []) or "none (no blob tracking)"
    out = []
    if res.get("tag") is not None:
        out.append(f"robot {res.get('robot')} board colour from tag {res['tag']} at ({num(res.get('u'), 0)},"
                   f"{num(res.get('v'), 0)}), {res.get('n_pixels')} px -> applied live, saved {res.get('saved')}")
    out.append(f"HSV {rng} ({res.get('source')})")
    n = res.get("candidates")
    f = res.get("fixes") or {}
    out.append(f"board-sized blobs in field {n}" + ("  <- want exactly 1" if n not in (None, 1) else "")
               + f" · fixes: tag {f.get('tag')} board {f.get('blob')} (missed {f.get('miss')}, too long since tag"
               f" {f.get('old')}) · heading conf {f.get('yaw_conf')} · board offset {f.get('off_cm')} cm")
    return out


def cmd_robotcal(c: Client, a) -> None:
    """`robotcal`: sample one robot's tag-board colour from the live frame (robot still, tag in view), or --show."""
    body = {"robot": a.robot, "show": True} if a.show else {"robot": a.robot, "k": a.k}
    say(*fmt_robotcal(need_ok(c.post("/robotcal", body), "robotcal")))


ROLLCAL_POLL_S = 0.5


def fmt_rollcal(fit: dict, current) -> list[str]:
    """ballvel.fit_decel's result -> one line per roll (m/s, m, s, m/s²; `[not used]` = fit_decel rejected it), then
    the verdict with the `set ball_decel=` command. `current` = the live ball_decel, for comparison."""
    out = []
    for i, r in enumerate(fit.get("rolls") or [], 1):
        out.append(f"  roll {i}: v0 {num(r['v0'])} m/s over {num(r['dist_m'])} m in {num(r['secs'])} s ->"
                   f" decel {num(r['decel'], 3)} m/s² (fit rms {num(r['rms_m'] * 100, 1)} cm)"
                   + ("" if r.get("used") else "  [not used]"))
    if fit.get("decel") is None:
        out.append("ROLLCAL: no clean free roll found (roll it faster than 0.15 m/s, straight, robot out of the way)")
    else:
        used = sorted(r["decel"] for r in fit["rolls"] if r.get("used"))
        out.append(f"ROLLCAL ball_decel {num(fit['decel'], 3)} m/s² (median of {len(used)} roll(s), "
                   f"{num(used[0], 3)}-{num(used[-1], 3)}; now {num(current, 3)}): python -m fc.ctl set ball_decel={num(fit['decel'], 3)}")
    return out


def cmd_rollcal(c: Client, a) -> None:
    """Collect raw ball sightings while the operator rolls the ball, then fit the deceleration."""
    from .ballvel import fit_decel   # stdlib only
    first = c.get("/ball_track?since=1e18")   # no point is that new: the reply is just the app's clock, to start from
    if not isinstance(first, dict) or "now" not in first:
        raise Fail("this app has no /ball_track (restart it with the current code)")
    since, pts = first["now"], []
    say(f"rollcal: roll the ball across the field {a.rolls}+ times in {num(a.secs, 0)} s (robot out of the way;"
        " let it roll free until it stops or hits something). Ctrl-C to finish early.")
    end = time.monotonic() + a.secs
    found = 0
    try:
        while time.monotonic() < end:
            time.sleep(ROLLCAL_POLL_S)
            res = c.get(f"/ball_track?since={since}")
            new = [tuple(p) for p in (res or {}).get("points") or []]
            if new:
                pts += new
                since = new[-1][0]
                n = len(fit_decel(pts)["rolls"])
                if n > found:
                    found = n
                    say(f"  {n} roll(s) seen")
                    if n >= a.rolls and a.stop_after:
                        break
    except KeyboardInterrupt:
        say("  (finished early)")
    fit = fit_decel(pts)
    current = (c.state().get("params") or {}).get("ball_decel")
    say(f"  {len(pts)} ball sightings", *fmt_rollcal(fit, current))
    if fit.get("decel") is None:
        raise Fail("rollcal: no rolls")
    if a.apply:
        res = c.post("/params", {"ball_decel": fit["decel"]})
        need_ok(res, "set ball_decel")
        say(f"set ball_decel={fit['decel']} (live; save a preset to keep it)")


def cmd_sleep(c: Client, a) -> None:
    """`sleep N`: for batch files."""
    time.sleep(a.secs)


# ---------------------------------------------------------------------------------------
# parser, batch, main
# ---------------------------------------------------------------------------------------
class Parser(argparse.ArgumentParser):
    """argparse prints and exits the process on a bad command line; this one raises Usage instead, so run_batch
    can check every line of a batch file before running any, and main() owns the exit code."""

    def error(self, message):
        raise Usage(f"{self.prog}: {message}")


def build_parser() -> Parser:
    """One subparser per command; each sets `fn` to its cmd_* handler (`batch`: None, main() runs run_batch). The
    help text is the module docstring, printed as written."""
    ap = Parser(prog="python -m fc.ctl", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default=os.environ.get("FC_URL", DEFAULT_URL))
    sub = ap.add_subparsers(dest="cmd", parser_class=Parser)
    sub.add_parser("status").set_defaults(fn=cmd_status)
    p = sub.add_parser("ops")
    p.add_argument("--json", action="store_true")
    p.set_defaults(fn=cmd_ops)
    p = sub.add_parser("op")
    p.add_argument("name")
    p.add_argument("pairs", nargs="*")
    p.set_defaults(fn=cmd_op)
    p = sub.add_parser("check")
    p.add_argument("robot")
    p.add_argument("--ball", action="store_true", help="also require the ball seen")
    p.add_argument("--yaw", type=float, default=None, help="robot heading in degrees (±20)")
    p.add_argument("--fps", type=float, default=15.0)
    p.add_argument("--calib", type=float, default=1.5)
    p.add_argument("--rtt", type=float, default=RTT_FAIL_MS, help="fail above this link RTT p95, ms")
    p.add_argument("--rtt-warn", type=float, default=RTT_WARN_MS, help="warn above this link RTT p95, ms")
    p.add_argument("--loss", type=float, default=LOSS_MAX, help="fail above this link loss (fraction)")
    p.set_defaults(fn=cmd_check)
    p = sub.add_parser("ready")
    p.add_argument("robot")
    p.add_argument("--preset", default=None)
    p.add_argument("--home", action="store_true", help="allowed to start the stack (HOMES the legs: robot on the stand); refused while the stack runs (down first)")
    p.add_argument("--back-cap", type=float, default=None,
                   help="walker backward cap for this start (0.30..0.60, default 0.3; notes/walker-backward.md ladder)")
    p.add_argument("--pov", choices=["on", "off"], default=None,
                   help="robot POV feed (fcctl cam start) once ready; default on if robots.json has a cam_url")
    p.set_defaults(fn=cmd_ready)
    p = sub.add_parser("getup", help="fallen / e-stopped robot back into play without homing (belly or feet first)")
    p.add_argument("robot")
    p.set_defaults(fn=cmd_getup)
    p = sub.add_parser("down")
    p.add_argument("robot")
    p.add_argument("--keep-stack", action="store_true")
    p.set_defaults(fn=cmd_down)
    p = sub.add_parser("estop")
    p.add_argument("robot", help="robot id or all")
    p.set_defaults(fn=cmd_estop)
    p = sub.add_parser("pi")
    p.add_argument("robot")
    p.set_defaults(fn=cmd_pi)
    p = sub.add_parser("preset")
    p.add_argument("name")
    p.set_defaults(fn=cmd_preset)
    p = sub.add_parser("set")
    p.add_argument("pairs", nargs="*")
    p.set_defaults(fn=cmd_set)
    p = sub.add_parser("drive")
    p.add_argument("robot")
    for k in ("vx", "vy", "wz", "secs"):
        p.add_argument(k, type=float)
    p.set_defaults(fn=cmd_drive)
    sub.add_parser("stop").set_defaults(fn=cmd_stop)
    p = sub.add_parser("test")
    p.add_argument("name")
    p.add_argument("pairs", nargs="*")
    p.add_argument("--wait", action="store_true")
    p.add_argument("--timeout", type=float, default=None)
    p.set_defaults(fn=cmd_test)
    p = sub.add_parser("show")
    p.add_argument("what", choices=["warmup", "kickoff", "go", "watch"])
    p.add_argument("pairs", nargs="*")
    p.add_argument("--wait", action="store_true")
    p.set_defaults(fn=cmd_show)
    p = sub.add_parser("last")
    p.add_argument("n", nargs="?", type=int, default=5)
    p.set_defaults(fn=cmd_last)
    p = sub.add_parser("ballcal")
    p.add_argument("xy", nargs="*", type=float)
    p.add_argument("--k", type=float, default=3.0)
    p.add_argument("--show", action="store_true")
    p.set_defaults(fn=cmd_ballcal)
    p = sub.add_parser("robotcal")
    p.add_argument("robot")
    p.add_argument("--k", type=float, default=3.0)
    p.add_argument("--show", action="store_true")
    p.set_defaults(fn=cmd_robotcal)
    p = sub.add_parser("rollcal")
    p.add_argument("--secs", type=float, default=40.0, help="collect this long (default 40)")
    p.add_argument("--rolls", type=int, default=4, help="ask for this many rolls")
    p.add_argument("--stop-after", action="store_true", help="finish as soon as --rolls rolls were seen")
    p.add_argument("--apply", action="store_true", help="set ball_decel live to the fitted value")
    p.set_defaults(fn=cmd_rollcal)
    p = sub.add_parser("sleep")
    p.add_argument("secs", type=float)
    p.set_defaults(fn=cmd_sleep)
    p = sub.add_parser("batch")
    p.add_argument("file")
    p.add_argument("--from", dest="start", type=int, default=1, help="first line number to run")
    p.add_argument("--no-pause", action="store_true", help="pause lines sleep their N seconds")
    p.add_argument("--stop-at-pause", action="store_true", help="exit 4 at each pause with the resume line")
    p.add_argument("--max-pause", type=float, default=None, help="with --no-pause: sleep at most this long (sim rehearsal)")
    p.set_defaults(fn=None)
    return ap


def run_batch(c: Client, a, ap: Parser, interactive: bool | None = None) -> None:
    """Run a batch file line by line (format and exit codes: module docstring).

    Every line is parsed before the first one runs. Tests are forced to --wait. A `pause` line: --no-pause sleeps;
    on a terminal it asks (Enter / q); otherwise it prints the resume command and raises Paused. `interactive`
    None = decide from stdin and --stop-at-pause (tests pass a value). The first Fail / HealthStop / Usage stops
    the batch: the resume line is printed here and the exception is marked `_said`, so main() does not print a
    Fail a second time. LOST_TAG_STREAK lost_tag results in a row become a HealthStop."""
    try:
        text = open(a.file).read()
    except OSError as e:
        raise Usage(f"batch: {e}")
    steps = parse_batch(text)
    for lineno, argv in steps:   # parse everything first: a typo on line 80 should not wait 9 minutes
        if argv[0] in ("pause", "batch"):
            if argv[0] == "batch":
                raise Usage(f"line {lineno}: no nested batch")
            continue
        try:
            sub = ap.parse_args(argv)
            if sub.fn is cmd_test:
                n = test_name(sub.name)
                if n not in ("imu_test", "drive"):
                    test_body(n, parse_kv(sub.pairs))
        except Usage as e:
            raise Usage(f"{a.file} line {lineno}: {e}")
    if interactive is None:
        interactive = sys.stdin.isatty() and not a.stop_at_pause
    resume = f"python -m fc.ctl batch {a.file}"
    t0, n, lost = time.monotonic(), 0, 0
    for lineno, argv in steps:
        if lineno < a.start:
            continue
        say(f"[{lineno}] {' '.join(argv)}")
        if argv[0] == "pause":
            secs, msg = parse_pause(argv[1:])
            if a.no_pause:
                if a.max_pause is not None:
                    secs = min(secs, a.max_pause)
                say(f"  PAUSE (no-pause, {num(secs)} s): {msg}")
                time.sleep(secs)
                continue
            if interactive:
                ans = input(f"  PAUSE: {msg}\n  Enter = continue, q = stop: ").strip().lower()
                if ans != "q":
                    continue
            say(f"PAUSED at line {lineno}: {msg}", f"resume: {resume} --from {_next_line(steps, lineno)}")
            raise Paused()
        sub = ap.parse_args(argv)
        if sub.fn is cmd_test:
            sub.wait = True
        try:
            res = sub.fn(c, sub)
            n += 1
            if sub.fn is cmd_test:
                lost = lost + 1 if isinstance(res, dict) and res.get("result") == "lost_tag" else 0
                if lost >= LOST_TAG_STREAK:
                    raise HealthStop(f"lost_tag {lost} tests in a row: the camera is not seeing the robot")
        except (Fail, Usage) as e:
            kind = "HEALTH STOP" if isinstance(e, HealthStop) else "FAILED"
            say(f"BATCH STOPPED at line {lineno} ({kind}): {e}", f"fix it, then resume: {resume} --from {lineno}")
            e._said = True
            raise
    say(f"BATCH DONE {a.file}: {n} commands in {num((time.monotonic() - t0) / 60, 1)} min")


def _next_line(steps, lineno: int) -> int:
    """The file line of the first command after `lineno`: where --from resumes after a pause."""
    later = [ln for ln, _ in steps if ln > lineno]
    return later[0] if later else lineno + 1


def _sigterm(*_):
    """SIGTERM handler: raise KeyboardInterrupt in the main thread, so a kill takes the same way out as Ctrl-C."""
    raise KeyboardInterrupt


def main(argv=None) -> int:
    """Parse, run one command (or a batch), return the exit code: 0 ok, 1 Fail, 2 Usage (also no command: prints the
    help), 3 HealthStop, 4 Paused, 130 Ctrl-C / SIGTERM.

    On an interrupt only cmd_test and cmd_drive send STOP on their way out. A robot op in flight (ready, getup,
    down, ...) runs in the app, not here: it goes on after ctl is gone."""
    ap = build_parser()
    try:
        a = ap.parse_args(argv)
        if not a.cmd:
            ap.print_help()
            return 2
        signal.signal(signal.SIGTERM, _sigterm)   # a killed ctl stops the running test like Ctrl-C does
        c = Client(a.url)
        if a.cmd == "batch":
            run_batch(c, a, ap)
        else:
            a.fn(c, a)
        return 0
    except Usage as e:
        print(f"usage error: {e}", file=sys.stderr)
        return e.code
    except Paused as e:
        return e.code
    except Fail as e:
        if not getattr(e, "_said", False):
            print(f"{'HEALTH STOP' if isinstance(e, HealthStop) else 'FAILED'}: {e}", flush=True)
        return e.code
    except KeyboardInterrupt:
        print("interrupted", flush=True)
        return 130


if __name__ == "__main__":
    sys.exit(main())

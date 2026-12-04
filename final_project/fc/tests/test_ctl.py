"""fc.ctl: parsing, formatting, batch control flow, and a live run against the sim app (dry-run robot ops)."""
import json
import math
import threading

import pytest

from fc import ctl
from fc.app import App, serve


# ---- pure parsing ---------------------------------------------------------------------------
def test_parse_kv_and_values():
    assert ctl.parse_kv(["vx=0.2", "robot=blue", "flag=true", "t=[1,2]"]) == {"vx": 0.2, "robot": "blue", "flag": True,
                                                                           "t": [1, 2]}
    for bad in (["vx"], ["=1"]):
        with pytest.raises(ctl.Usage):
            ctl.parse_kv(bad)


def test_test_body_translates_and_refuses_typos():
    b = ctl.test_body("goto", {"x": 0.5, "y": -0.4, "yaw": 90})
    assert b["action"] == "test" and b["test"] == "goto" and b["target"][:2] == [0.5, -0.4]
    assert math.isclose(b["target"][2], math.pi / 2, abs_tol=1e-3) and "x" not in b and "yaw" not in b
    assert ctl.test_body("goto", {"target": "0.1,0.2"})["target"] == [0.1, 0.2]
    assert ctl.test_body("push", {})["test"] == "push_ball"
    assert ctl.test_body("step", {"vx": 0.2, "seconds": 1.5, "robot": "blue"}) == {
        "action": "test", "test": "step", "vx": 0.2, "seconds": 1.5, "robot": "blue"}
    assert ctl.test_body("sim_eval", {"args": "--help"})["args"] == "--help"
    assert ctl.test_body("autoplay", {"minutes": 3})["minutes"] == 3
    assert ctl.test_timeout("autoplay", {}, {"minutes": 3}) == 210 and ctl.test_timeout("autoplay", {}, {"minutes": 0}) == math.inf
    for name, kv in (("step", {"vz": 1}), ("goto", {"x": 1}), ("nope", {}), ("goto", {"x": 1, "y": 2, "yaw": "east"})):
        with pytest.raises(ctl.Usage):
            ctl.test_body(name, kv)


def test_parse_batch_and_pause():
    text = "# comment\n\nstatus\n  test step vx=0.1   # trailing\npause 12 place ball at centre\npause hello there\n"
    steps = ctl.parse_batch(text)
    assert steps == [(3, ["status"]), (4, ["test", "step", "vx=0.1"]), (5, ["pause", "12", "place", "ball", "at", "centre"]),
                     (6, ["pause", "hello", "there"])]
    assert ctl.parse_pause(steps[2][1][1:]) == (12.0, "place ball at centre")
    assert ctl.parse_pause(["hello", "there"]) == (0.0, "hello there")
    assert ctl._next_line(steps, 4) == 5 and ctl._next_line(steps, 6) == 7


def test_s1_batch_parses():
    from pathlib import Path
    path = Path(ctl.__file__).parent / "sessions" / "S1.batch"
    ap = ctl.build_parser()
    steps = ctl.parse_batch(path.read_text())
    cmds = [argv[0] for _, argv in steps]
    for argv in (a for _, a in steps if a[0] not in ("pause", "sleep")):
        sub = ap.parse_args(argv)
        if sub.fn is ctl.cmd_test:
            ctl.test_body(sub.name, ctl.parse_kv(sub.pairs))
    assert cmds[-3:] == ["pause", "down", "status"]
    tests = [a[1] for _, a in steps if a[0] == "test"]
    assert tests.count("push_ball") == 7 and tests.count("goalie") == 5 and tests.count("deadman") == 1
    # pre-flight review: the link E-STOP is first tested ON THE STAND, before any floor motion
    i_estop, i_floor = cmds.index("estop"), cmds.index("check")
    first_motion = min(i for i, (_, a) in enumerate(steps) if a[0] == "test")
    assert cmds.count("estop") == 2 and i_estop < i_floor < first_motion
    assert cmds[i_estop - 2:i_estop] == ["ready", "drive"] and cmds[i_estop - 3] == "pause"
    # the estop step at the end needs a standing robot with the bridge up: a ready after the last down --keep-stack
    last_estop = len(cmds) - 1 - cmds[::-1].index("estop")
    keep = max(i for i, (_, a) in enumerate(steps) if a[:3] == ["down", "blue", "--keep-stack"])
    assert "ready" in cmds[keep:last_estop]
    # check never straight after ready (loss window): a sleep of >= 10 s in between
    for i, (_, a) in enumerate(steps):
        if a[0] == "check":
            j = max(k for k in range(i) if cmds[k] == "ready")
            assert any(steps[k][1][0] == "sleep" and float(steps[k][1][1]) >= 10 for k in range(j, i)), i
    # fast block (after the fast-play-robot ready): every goto at 0.3/1.0, every fast step/push/goalie at 0.75/2.0
    i_fast = next(i for i, (_, a) in enumerate(steps) if "fast-play-robot" in a)
    lim = None
    for _, a in steps[i_fast:]:
        if a[0] == "set" and any(x.startswith("max_vx=") for x in a):
            lim = a[1:]
        if a[0] == "test" and a[1] == "goto":
            assert lim == ["max_vx=0.3", "max_wz=1.0"], a
        if a[0] == "test" and a[1] in ("step", "push_ball", "goalie"):
            assert lim == ["max_vx=0.75", "max_wz=2.0"], a
    fast_steps = [a for _, a in steps[i_fast:] if a[:2] == ["test", "step"]]
    assert "vx=0.75" in fast_steps[1] and "seconds=0.8" in fast_steps[1]       # short open loop first
    first_fast_push = next(i for i, (_, a) in enumerate(steps) if i > i_fast and a[:2] == ["test", "push_ball"])
    assert all(a[1] != "push_ball" for _, a in steps[i_fast:first_fast_push] if a[0] == "test")
    assert "LIGHT BALL" in " ".join(next(a for _, a in reversed(steps[:first_fast_push]) if a[0] == "pause"))
    # slow pushes: 25 s timeout; goalie gain and start pose before the first goalie run
    assert ["set", "test_timeout_s=25"] in [a for _, a in steps[:cmds.index("down")]]
    i_goalie = next(i for i, (_, a) in enumerate(steps) if a[:2] == ["test", "goalie"])
    before = [a for _, a in steps[i_fast:i_goalie]]
    assert any(a[0] == "set" and a[1].startswith("k_goalie=") for a in before)
    assert ["test", "goto", "x=-1.05", "y=0", "yaw=90"] in before
    # a Pi temperature line before every pause once the robot is up (from the first ready on)
    first_ready = cmds.index("ready")
    pauses_after = [i for i, c in enumerate(cmds) if c == "pause" and i > first_ready]
    with_pi = [i for i in pauses_after if "pi" in cmds[max(0, i - 2):i]]
    assert len(with_pi) >= len(pauses_after) - 6, (len(with_pi), len(pauses_after))
    # the resume hints in the batch name exact lines: keep them true
    lines = path.read_text().splitlines()
    assert lines[183 - 1].startswith("# ---- 9.") and lines[190 - 1].startswith("set k_goalie=")


# ---- formatting -----------------------------------------------------------------------------------
STEP = {"run": "20261124T003016Z-step", "result": "done", "robot": "blue", "preset": "fast-play-robot", "time_s": 3.71,
        "cmd": [0.75, 0.0, 0.0], "gain_lin": 0.967, "gain_wz": None, "latency_s": 0.14, "onset_s": 0.3,
        "heading_bias_deg": -9.8, "lateral_m": -0.192, "yaw_drift_deg_per_m": -12.5, "dist_m": 0.874,
        "cmd_dist_m": 0.904, "pass": {"latency": True, "bias": False},
        "metrics": {"time_s": 3.72, "loop_overruns": 0, "robots": {
            "blue": {"seen_frac": 1.0, "path_m": 2.028, "stale_stops": 0, "wz_reversals": 0, "fast_reversals": 0,
                     "spin_frac": 0.0, "imu_worst": "ok", "loss": 0.0, "rtt_p95_ms": 8.2, "final": [0.191, -0.182, -0.253]},
            "red": {"seen_frac": 0.98, "path_m": 1.4}}}}


def test_fmt_summary_step_is_short_and_has_the_numbers():
    lines = ctl.fmt_summary(STEP, run_dir="/x/fc/runs/20261124T003016Z-step")
    assert 3 <= len(lines) <= 6 and all(len(x) < 220 for x in lines)
    assert lines[0].startswith("DONE step blue 3.7s preset fast-play-robot")
    assert "gain_lin 0.97" in lines[1] and "latency 0.14s" in lines[1] and "latency=ok bias=FAIL" in lines[1]
    assert lines[2].startswith("blue: seen 1 ") and "final (0.19,-0.18,-14°)" in lines[2] and "red" not in "".join(lines)
    assert lines[-1] == "dir /x/fc/runs/20261124T003016Z-step"
    assert len(ctl.fmt_summary(STEP, compact=True)) == 2


def test_fmt_summary_other_tests_and_problems():
    dm = {"result": "stopped", "robot": "blue", "stop_time_s": 0.32, "coast_m": 0.029, "speed_before": 0.108,
          "vx": 0.1, "mute_s": 2.0, "pass": True, "emulated": True}
    assert "stop_time 0.32s" in ctl.fmt_summary(dm, "R-deadman")[1]
    goto = {"result": "reached", "robot": "blue", "target": [0.2, 0.3], "final": [0.16, 0.212, 0.821],
            "pos_err_m": 0.096, "heading_err_deg": -11.2, "pass": False}
    assert "pos_err 0.096m" in ctl.fmt_summary(goto, "R-goto")[1] and "pass FAIL" in ctl.fmt_summary(goto, "R-goto")[1]
    assert ctl.fmt_summary({"result": "done", "conceded": 1, "saved": 2, "shots": 3}, "R-goalie")[1] == \
        "conceded 1 saved 2 shots 3"
    assert "blue 2 - red 1" in ctl.fmt_summary({"result": "full_time", "score": {"blue": 2, "red": 1}}, "R-match")[1]
    est = ctl.fmt_summary({"result": "estopped", "robot": "blue", "estop": {"blue": {"by": "operator"}}}, "R-step")
    assert est[0].startswith("ESTOPPED") and any(x.startswith("! estop") for x in est)
    assert ctl.fmt_summary(None, "R-step") == ["R-step: no summary (still running, or the app was stopped)"]
    sim_eval = ctl.fmt_summary({"result": "ok", "returncode": 0, "output_tail": "a\nb\nc\nd\n"}, "R-sim_eval")
    assert sim_eval[1].splitlines()[1:] == ["  | b", "  | c", "  | d"]
    assert ctl.fmt_summary({"result": "ok", "returncode": 0, "output_tail": "a\nb\n"}, "R-sim_eval", compact=True)[1] == "rc 0"


def test_fmt_pass():
    assert ctl.fmt_pass({"latency": True, "bias": None}) == "latency=ok bias=-"   # a turn step has no walk bias
    assert ctl.fmt_pass(False) == "FAIL" and ctl.fmt_pass(None) == "-"


def test_run_test_name():
    assert ctl.run_test_name({}, "20261124T011715Z-step-2") == "step"
    assert ctl.run_test_name({}, "20261124T011715Z-push_ball") == "push_ball"
    assert ctl.run_test_name({"test": "goto"}, "x") == "goto" and ctl.run_test_name({}, None) == "?"


def test_health_stop_classification():
    assert ctl.is_health_stop({"result": "stopped"})                          # operator STOP
    assert not ctl.is_health_stop({"result": "stopped", "stop_time_s": 0.3})  # deadman came to rest
    for r in ("estopped", "imu_bad", "mux_lost", "edge", "replaced", "loop_error"):
        assert ctl.is_health_stop({"result": r})
    for r in ("done", "goal", "timeout", "reached", "still_moving", "full_time", "own_goal", "lost_tag"):
        assert not ctl.is_health_stop({"result": r})
    assert ctl.is_health_stop(None)


CAMERA_STATE = {
    "source": "camera", "mode": "step", "dry_run_ops": False, "active": ["blue"],
    "test": {"name": "step", "robot": "blue", "elapsed": 1.24, "phase": "cmd"},
    "preset": {"name": "fast-play-robot", "modified": ["max_vx"], "stack": {"speed_cap": 0.8}},
    "loop": {"hz": 30.04, "overruns": 2}, "params": {"stale_stop_s": 0.5},
    "world": {"ball": {"x": 0.1, "y": -0.2, "age": 0.05}, "robots": {"blue": {"x": -0.8, "y": 0.0, "yaw": 0.05, "age": 0.06}}},
    "eye": {"fps": 29.6, "calibrated": True, "calib_err_px": 0.84, "message": "4 corner tags"},
    "link": {"blue": {"auth": "ok", "connected": True, "rtt_p95_ms": 9.4, "loss": 0.0, "ack_age": 0.03,
                      "imu": {"level": "ok", "tilt_deg": 2.1}, "hold": None}},
    "stack": {"blue": {"speed_cap": 0.8, "heading_hold": "on", "warn": []}},
    "estop": {}, "imu_bad": [], "mux_lost": [],
    "ops": {"blue": {"op": "ready", "running": False, "rc": 0}},
    "play": {"robots": {"blue": {"health": {"level": "ok", "text": "ready"}, "phase": "ready"}}, "banners": []},
}


def test_fmt_status_camera():
    lines = ctl.fmt_status(CAMERA_STATE)
    assert len(lines) == 3
    assert lines[0] == ("camera · mode step · test step(blue) 1.2s cmd · preset fast-play-robot* [speed_cap=0.8]"
                        " · loop 30Hz ovr 2 · ball (0.1,-0.2) 0.1s")
    assert lines[1].startswith("eye 29.6fps calib ok err 0.84px")
    b = lines[2]
    for part in ("blue: OK 'ready'", "phase ready", "link ok p95 9.4ms loss 0% ack 0", "imu ok 2.1°", "cap 0.8 hh on",
                 "pose (-0.8,0,3°) 0.1s", "op ready rc 0"):
        assert part in b, part


def test_fmt_status_estopped_and_unseen():
    st = {**CAMERA_STATE, "estop": {"blue": {"confirmed": False, "by": "operator", "text": "x"}}, "imu_bad": ["blue"],
          "world": {"ball": None, "robots": {}}, "eye": None, "test": None,
          "stack": {"blue": {"speed_cap": None, "warn": ["max_vx 0.75 > stock walker cap 0.49"]}},
          "play": {"robots": {"blue": {"health": {"level": "bad", "text": "E-STOPPED"}}},
                   "banners": [{"kind": "estop", "text": "Blue E-STOP sent: waiting"}]}}
    lines = ctl.fmt_status(st)
    assert "ball NOT SEEN" in lines[0] and "test -" in lines[0]
    assert "ESTOPPED(UNCONFIRMED by operator)" in lines[1] and "IMU-BAD" in lines[1] and "pose NOT SEEN" in lines[1]
    assert lines[2].startswith("  warn: max_vx") and lines[3].startswith("  banner: Blue E-STOP")


def test_check_robot_gates():
    ok, notes = ctl.check_robot(CAMERA_STATE, "blue", ball=True, yaw=0)
    assert ok and notes[0].startswith("ok: ")
    bad = {**CAMERA_STATE, "eye": {**CAMERA_STATE["eye"], "fps": 9, "calib_err_px": 2.0},
           "link": {"blue": {**CAMERA_STATE["link"]["blue"], "rtt_p95_ms": 310.0, "loss": 0.05}}}
    ok, notes = ctl.check_robot(bad, "blue", yaw=90)
    assert not ok and all(k in notes[0] for k in ("eye 9fps", "calib 2px", "p95 310ms", "loss 5% (max 2%)", "yaw 3°"))
    wifi = {**CAMERA_STATE, "link": {"blue": {**CAMERA_STATE["link"]["blue"], "loss": 0.002}}}   # real Wi-Fi: 0.2 %
    assert ctl.check_robot(wifi, "blue", ball=True, yaw=0)[0]
    ok, notes = ctl.check_robot(wifi, "blue", ball=True, yaw=0, loss=0.0)
    assert not ok and "loss 0.2% (max 0%)" in notes[0]                 # not "loss 0 (max 0)"
    assert ctl.pct(0.0007) == "0.07%" and ctl.pct(None) == "-"


def test_check_robot_rtt_warns_then_fails_like_real_networks():
    """The old 20 ms limit failed every real network (venue Wi-Fi p95 ~85 ms played fine): warn over 120, fail over 250."""
    from fc.play import RTT_FAIL_MS, RTT_WARN_MS
    assert (ctl.RTT_WARN_MS, ctl.RTT_FAIL_MS) == (RTT_WARN_MS, RTT_FAIL_MS)
    at = lambda ms: ctl.check_robot({**CAMERA_STATE, "link": {"blue": {**CAMERA_STATE["link"]["blue"], "rtt_p95_ms": ms}}}, "blue")  # noqa: E731
    ok, notes = at(85.0)
    assert ok and not any(n.startswith("warn") for n in notes)
    ok, notes = at(180.0)
    assert ok and any(n.startswith("warn: p95 180ms") for n in notes)
    ok, notes = at(260.0)
    assert not ok and "p95 260ms" in notes[0]
    assert not ctl.check_robot(CAMERA_STATE, "red")[0]
    sim = {**CAMERA_STATE, "source": "sim", "eye": None, "link": None}
    assert ctl.check_robot(sim, "blue", yaw=90)[0]       # sim: the yaw gate is about the camera, not checked


def test_pi_line():
    st = {"phase": "ready", "temp_c": 61.2, "throttled": "0x0", "load": [1.5, 1.2, 1.0], "bridge": {"alive": True},
          "speed_cap": 0.8, "liedown": True, "estopped": False}
    line, why = ctl.pi_line("blue", st)
    assert line.startswith("PI blue: 61.2 C throttled 0x0 · load 1.5 · phase ready · bridge up") and why is None
    line, why = ctl.pi_line("blue", {**st, "temp_c": 77.0, "throttled": "0x80000", "estopped": True,
                                     "estop": {"reason": "link"}})
    assert "77 C HOT" in line and "(!)" in line and "ESTOPPED(link)" in line and why is None
    assert "let it cool" in ctl.pi_line("blue", {**st, "temp_c": 80.5})[1]
    assert ctl.pi_line("blue", {"phase": "off"})[1] == "no temperature in fcctl status"
    assert "lean on camera off" in ctl.pi_line("blue", {**st, "lean": "on", "camera": False})[0]
    assert "lean" not in ctl.pi_line("blue", st)[0]


def test_pi_heat_line():
    assert ctl.pi_heat_line({"heat": None}) is None and ctl.pi_heat_line({}) is None
    st = {"heat": {"cpu": {"governor": "ondemand", "cur_mhz": 2400, "max_mhz": 2400},
                   "fan": {"state": 4, "max_state": 4, "rpm": 9765},
                   "top": [{"pid": 1, "pct": 38.0, "cmd": "camera_node"}, {"pid": 2, "pct": 4.2, "cmd": "pupper-rs"}]}}
    line = ctl.pi_heat_line(st)
    assert "cpu ondemand 2400/2400 MHz" in line and "fan 4/4 9765 rpm" in line
    assert "top camera_node 38%, pupper-rs 4.2%" in line


def test_progress_line():
    s = ctl.progress_line({"phase": "waiting_operator", "ok": True, "elapsed": 12.04, "msg": "waiting",
                           "action": "press Options"})
    assert s == "    12.0s waiting_operator: waiting [action press Options]"
    s = ctl.progress_line({"phase": "error", "ok": False, "elapsed": 2.1, "msg": "still standing", "at": "lying_down"})
    assert "error FAIL: still standing [at lying_down]" in s


# ---- batch control flow with a fake client ----------------------------------------------------------
class FakeClient:
    def __init__(self, fail_on=None):
        self.posts, self.fail_on = [], fail_on

    def state(self):
        return {"source": "sim", "active": ["blue"], "params": {}, "preset": {}, "estop": {}}

    def get(self, path):
        return []

    def post(self, path, body):
        self.posts.append((path, body))
        if self.fail_on and body.get(self.fail_on[0]) == self.fail_on[1]:
            return {"ok": False, "error": "nope"}
        return {"ok": True, "applied": body, "errors": []}


def test_wait_summary_polls_through_404_until_written(monkeypatch):
    """summary.json is written on a side thread: a 404 right after the run ends is 'not yet', not a
    failure (seen as a flaky `drive` exit 1 under CPU load). Other errors still raise."""
    monkeypatch.setattr(ctl.time, "sleep", lambda s: None)

    class C:
        def __init__(self, err):
            self.err, self.gets = err, 0

        def get(self, path):
            self.gets += 1
            if self.gets == 1:
                raise ctl.Fail(self.err)
            return {"result": "stopped"}

        def state(self):
            return {}
    assert ctl.wait_summary(C("HTTP 404 from http://x/runs/r/summary.json"), "r") == {"run": "r", "result": "stopped"}
    with pytest.raises(ctl.Fail):
        ctl.wait_summary(C("HTTP 500 from http://x/runs/r/summary.json"), "r")


def _batch(tmp_path, text, *flags):
    f = tmp_path / "b.batch"
    f.write_text(text)
    ap = ctl.build_parser()
    return ap, ap.parse_args(["batch", str(f), *flags])


def test_batch_stops_at_pause_with_resume_line(tmp_path, capsys):
    ap, a = _batch(tmp_path, "set max_vx=0.2\npause 3 place ball at centre\nset max_vx=0.3\n", "--stop-at-pause")
    c = FakeClient()
    with pytest.raises(ctl.Paused):
        ctl.run_batch(c, a, ap)
    out = capsys.readouterr().out
    assert "PAUSED at line 2: place ball at centre" in out and "--from 3" in out
    assert c.posts == [("/params", {"max_vx": 0.2})]
    a.start = 3
    ctl.run_batch(c, a, ap)                                   # resume
    assert c.posts[-1] == ("/params", {"max_vx": 0.3}) and "BATCH DONE" in capsys.readouterr().out


def test_batch_no_pause_sleeps_capped(tmp_path, capsys, monkeypatch):
    slept = []
    monkeypatch.setattr(ctl.time, "sleep", lambda s: slept.append(s))
    ap, a = _batch(tmp_path, "pause 300 cool down\nsleep 2\n", "--no-pause", "--max-pause", "1")
    ctl.run_batch(FakeClient(), a, ap)
    assert slept == [1.0, 2.0]


def test_batch_interactive_pause_q_stops(tmp_path, capsys, monkeypatch):
    answers = iter(["", "q"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    ap, a = _batch(tmp_path, "pause one\nstop\npause two\nstop\n")
    c = FakeClient()
    with pytest.raises(ctl.Paused):
        ctl.run_batch(c, a, ap, interactive=True)
    assert len(c.posts) == 1 and "--from 4" in capsys.readouterr().out


def test_batch_stops_at_first_failure_and_validates_first(tmp_path, capsys):
    ap, a = _batch(tmp_path, "preset slow\npreset nope\nstop\n")
    c = FakeClient(fail_on=("name", "nope"))
    with pytest.raises(ctl.Fail):
        ctl.run_batch(c, a, ap)
    out = capsys.readouterr().out
    assert "BATCH STOPPED at line 2 (FAILED)" in out and "--from 2" in out
    assert [b for _, b in c.posts] == [{"op": "load", "name": "slow"}, {"op": "load", "name": "nope"}]
    ap, a = _batch(tmp_path, "stop\ntest step vz=1\n")         # typo on a later line: nothing runs
    c = FakeClient()
    with pytest.raises(ctl.Usage):
        ctl.run_batch(c, a, ap)
    assert not c.posts
    ap, a = _batch(tmp_path, "batch other.batch\n")
    with pytest.raises(ctl.Usage):
        ctl.run_batch(FakeClient(), a, ap)


def test_main_exit_codes(capsys):
    assert ctl.main([]) == 2
    assert ctl.main(["test", "nope"]) == 2
    assert ctl.main(["--url", "http://127.0.0.1:9", "status"]) == 1
    assert "app not reachable" in capsys.readouterr().out


# ---- live: the real app in sim, robot ops dry-run ----------------------------------------------------
@pytest.fixture
def live(tmp_path):
    app = App("sim", dry_run_ops=True, runs_root=tmp_path / "runs", presets_dir=ctl_presets(tmp_path))
    app.start()
    srv = serve(app, "127.0.0.1", 0)
    url = f"http://127.0.0.1:{srv.server_address[1]}"
    import time
    end = time.monotonic() + 30
    while not (app.world and len(app.world.robots) == 2) and time.monotonic() < end:
        time.sleep(0.05)
    assert app.world and len(app.world.robots) == 2, "sim never delivered both robots"
    yield app, url
    app.close()
    threading.Thread(target=srv.shutdown, daemon=True).start()   # it waits up to 0.5 s for the serve loop


def ctl_presets(tmp_path):
    d = tmp_path / "presets"
    d.mkdir()
    (d / "capped.json").write_text('{"_stack": {"speed_cap": 0.8}, "max_vx": 0.2}\n')
    return d


def test_live_status_step_and_ops(live, capsys):
    app, url = live
    run = lambda *a: ctl.main(["--url", url, *a])  # noqa: E731
    assert run("status") == 0
    out = capsys.readouterr().out.splitlines()
    assert out[0].startswith("sim dry-run-ops · mode idle") and out[1].startswith("blue: OK 'simulated'")
    assert run("test", "step", "vx=0.2", "seconds=0.6", "--wait") == 0
    out = capsys.readouterr().out.splitlines()
    assert 3 <= len(out) <= 6 and out[0].startswith("DONE step blue") and "gain_lin" in out[1]
    assert run("last", "1") == 0 and capsys.readouterr().out.startswith("DONE step blue")
    assert run("ready", "blue", "--preset", "capped") == 0
    out = capsys.readouterr().out
    assert "preset capped: 1 keys, stack speed_cap=0.8" in out and "--speed-cap 0.80" in out and "READY blue (dry run" in out
    assert run("down", "blue", "--keep-stack") == 0
    assert "fcctl.sh down --keep-stack" in capsys.readouterr().out
    assert run("pi", "blue") == 0 and "PI blue (dry run" in capsys.readouterr().out
    assert run("estop", "blue") == 0 and "E-STOP blue: confirmed" in capsys.readouterr().out
    assert run("test", "step", "vx=0.1", "--wait") == 1             # refused while latched
    assert "estopped" in capsys.readouterr().out
    assert run("ready", "blue") == 0 and "blue" not in app.estops     # dry-run Ready re-arms
    assert run("set", "max_vx=0.1") == 0 and app.params["max_vx"] == 0.1
    assert run("set", "max_vx=9") == 1
    assert run("drive", "blue", "0.2", "0", "0", "0.5") == 0
    out = capsys.readouterr().out
    assert "DRIVE blue vx 0.2" in out and "clipped to max_vx 0.1" in out and app.mode == "idle"


def test_live_health_stop_and_sim_skips_robot_ops(live, capsys, tmp_path):
    app, url = live
    run = lambda *a: ctl.main(["--url", url, *a])  # noqa: E731
    import threading
    import time

    def press_space_mid_test():   # operator presses space once the test is really running (not a fixed delay)
        end = time.monotonic() + 30
        while not ((app.test or {}).get("name") == "push_ball") and time.monotonic() < end:
            time.sleep(0.02)
        time.sleep(0.3)
        app.stop()
    threading.Thread(target=press_space_mid_test, daemon=True).start()
    assert run("test", "push_ball", "--wait") == 3
    assert "HEALTH STOP" in capsys.readouterr().out
    app.dry_run_ops = False                                         # plain sim: ops would ssh the robot
    app.estop("blue")
    assert run("ready", "blue", "--home") == 0 and "blue" not in app.estops and not app.ops
    assert run("down", "blue") == 0 and not app.ops
    assert "skipped" in capsys.readouterr().out
    time.sleep(0.1)


class RealOpsClient:
    """Camera source, real robot ops: /robot posts finish at once with scripted fcctl output."""

    def __init__(self, status_phase, ready_lines, connected=False, rc=0):
        self.posts, self.ops = [], {}
        self.out = {"status": json.dumps({"phase": status_phase}) + "\n" if status_phase else "ssh: timeout\n",
                    "ready": "".join(json.dumps(x) + "\n" for x in ready_lines), "down": ready_lines and ""}
        self.connected, self.rc, self.seq = connected, rc, 0

    def state(self):
        return {"source": "camera", "dry_run_ops": False, "active": ["blue"], "ops": self.ops, "preset": {"stack": {}},
                "link": {"blue": {"connected": self.connected}}, "estop": {}}

    def get(self, path):
        return {}

    def post(self, path, body):
        self.posts.append((path, body))
        if path == "/robot":
            op = body["op"]
            self.seq += 1
            self.ops["blue"] = {"op": op, "cmd": f"ssh mts {op}", "running": False, "out": self.out.get(op, ""),
                                "rc": self.rc if op in ("ready", "getup") else 0, "seq": self.seq}
            return {"ok": True, "cmd": f"ssh mts {op}", "seq": self.seq}
        return {"ok": True}


READY_LINES = [{"phase": "begin", "ok": True, "elapsed": 0.0, "msg": "profile stock"},
               {"phase": "homed", "ok": True, "elapsed": 0.9, "msg": "homed", "speed_cap": 0.49, "heading_hold": "on"},
               {"phase": "ready", "ok": True, "elapsed": 11.2, "msg": "ready to play", "done": True}]


def test_run_op_follows_its_op_by_seq_not_by_cmd_text():
    """The app rewrites an op's cmd when it goes via a fallback host (app._ssh_via): comparing cmd text made every
    fc.ctl robot command fail with "replaced by another op" while the op ran on. The op's seq tells it apart."""
    class Fallback(RealOpsClient):
        def post(self, path, body):
            res = super().post(path, body)
            if path == "/robot":
                self.ops["blue"]["cmd"] = "ssh pi@10.0.0.7 " + body["op"]       # what _ssh_via leaves in ops[rid]
            return res

    c = Fallback("homed", READY_LINES)
    op = ctl.run_op(c, "blue", {"op": "status"}, 5)
    assert op["op"] == "status" and op["cmd"].startswith("ssh pi@10.0.0.7") and not op["running"]

    class Replaced(RealOpsClient):
        def post(self, path, body):
            res = super().post(path, body)
            if path == "/robot":
                self.ops["blue"] = {**self.ops["blue"], "op": "down", "seq": self.seq + 1}   # same cmd text, newer op
            return res

    with pytest.raises(ctl.Fail, match=r"replaced by another op \(down\)"):
        ctl.run_op(Replaced("homed", READY_LINES), "blue", {"op": "status"}, 5)


def test_ready_refuses_to_home_without_flag(capsys):
    ap = ctl.build_parser()
    c = RealOpsClient("off", READY_LINES)
    with pytest.raises(ctl.Fail, match="HOME the legs"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))
    assert [b["op"] for p, b in c.posts if p == "/robot"] == ["status"]
    c = RealOpsClient(None, READY_LINES)                       # status unreadable: same refusal
    with pytest.raises(ctl.Fail, match="phase unknown"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))
    c = RealOpsClient("off", READY_LINES)
    ctl.cmd_ready(c, ap.parse_args(["ready", "blue", "--home"]))
    assert c.posts[-1] == ("/robot", {"robot": "blue", "op": "ready", "confirm": True, "home": True})
    out = capsys.readouterr().out
    c = RealOpsClient("homed", READY_LINES)                    # no --home: the app sends fcctl ready --no-home
    ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))
    assert c.posts[-1] == ("/robot", {"robot": "blue", "op": "ready", "confirm": True, "home": False})
    assert "homed [speed_cap 0.49] [heading_hold on]" in out and out.rstrip().endswith("READY blue · cap 0.49 hh on")


def test_ready_back_cap_flag(capsys):
    ap = ctl.build_parser()
    lines = [READY_LINES[0], {**READY_LINES[1], "speed_cap": 1.5, "back_cap": 0.45}, READY_LINES[2]]
    c = RealOpsClient("off", lines)
    ctl.cmd_ready(c, ap.parse_args(["ready", "blue", "--home", "--back-cap", "0.45"]))
    assert c.posts[-1] == ("/robot", {"robot": "blue", "op": "ready", "confirm": True, "home": True, "back_cap": 0.45})
    out = capsys.readouterr().out
    assert "[speed_cap 1.5] [back_cap 0.45]" in out and out.rstrip().endswith("READY blue · cap 1.5 hh on back 0.45")
    c = RealOpsClient("off", lines)                             # the stack runs another back cap: refused
    with pytest.raises(ctl.Fail, match="back_cap 0.4 but the stack runs 0.45"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue", "--home", "--back-cap", "0.4"]))


def test_ready_waits_for_the_startup_status_in_flight(monkeypatch, capsys):
    """The camera app runs one fcctl status per robot at start (2-8 s); an immediate `ctl ready` waits for it
    instead of failing on "status still running". Any other running op still refuses."""
    monkeypatch.setattr(ctl.time, "sleep", lambda s: None)

    class Busy(RealOpsClient):
        def __init__(self, busy_op, polls):
            super().__init__("homed", READY_LINES, connected=False)
            self.ops["blue"] = {"op": busy_op, "cmd": "ssh mts startup", "running": True, "out": ""}
            self.polls = polls

        def state(self):
            st = super().state()
            if self.ops["blue"]["cmd"] == "ssh mts startup":
                self.polls -= 1
                self.ops["blue"]["running"] = self.polls > 0
            return st

        def post(self, path, body):
            cur = self.ops["blue"]
            if path == "/robot" and cur.get("running"):
                self.posts.append((path, body))
                return {"ok": False, "error": f"{cur['op']} still running on blue"}
            return super().post(path, body)

    ap = ctl.build_parser()
    c = Busy("status", polls=5)
    ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))
    assert [b["op"] for p, b in c.posts if p == "/robot"] == ["status", "status", "ready"]
    assert "READY blue" in capsys.readouterr().out
    c = Busy("ready", polls=5)                                   # a running ready is not waited for
    with pytest.raises(ctl.Fail, match="still running"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))


def test_down_aborted_by_estop_is_a_health_stop(capsys):
    ap = ctl.build_parser()
    c = RealOpsClient("ready", [])
    c.out["down"] = "".join(json.dumps(x) + "\n" for x in [
        {"phase": "begin", "ok": True, "elapsed": 0.0, "msg": "down"},
        {"phase": "lowering", "ok": True, "elapsed": 1.0, "msg": "lowering", "gentle": True},
        {"phase": "aborted", "ok": False, "elapsed": 1.6, "msg": "LOWERING ABORTED by E-STOP (link)", "estop": "link"},
        {"phase": "down", "ok": True, "elapsed": 4.0, "msg": "stack stopped", "aborted": "link", "done": True}])
    with pytest.raises(ctl.HealthStop, match="aborted by E-STOP"):
        ctl.cmd_down(c, ap.parse_args(["down", "blue"]))
    assert "lowering ABORTED by E-STOP (link)" in capsys.readouterr().out


def test_ready_without_status_when_bridge_acks_and_homed_next(capsys):
    ap = ctl.build_parser()
    c = RealOpsClient("off", READY_LINES[:1] + [{"phase": "homed", "ok": True, "next": "ready", "done": True}],
                      connected=True)
    ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))         # bridge acks: stack runs, cannot home
    assert [b["op"] for p, b in c.posts if p == "/robot"] == ["ready"]
    assert "HOMED blue: move it to the floor" in capsys.readouterr().out
    c = RealOpsClient("homed", [{"phase": "error", "ok": False, "msg": "another profile running", "at": "profile"}], rc=1)
    with pytest.raises(ctl.Fail, match="another profile running"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue"]))


def test_ready_home_refuses_while_the_stack_runs():
    """`ready --home` on a running stack would re-arm and STAND (Nov 27, on the stand): refuse, say down first."""
    ap = ctl.build_parser()
    c = RealOpsClient("off", READY_LINES, connected=True)       # bridge acks: stack alive
    with pytest.raises(ctl.Fail, match=r"stack alive \(bridge acking\).*`down blue` first"):
        ctl.cmd_ready(c, ap.parse_args(["ready", "blue", "--home"]))
    assert not [b for p, b in c.posts if p == "/robot"]          # nothing sent to the robot
    for phase in ("homed", "standing", "ready"):                 # no acks, but fcctl says the stack runs
        c = RealOpsClient(phase, READY_LINES, connected=False)
        with pytest.raises(ctl.Fail, match=f"stack alive \\(phase {phase}\\)"):
            ctl.cmd_ready(c, ap.parse_args(["ready", "blue", "--home"]))
        assert [b["op"] for p, b in c.posts if p == "/robot"] == ["status"]


# ---- camera paused, goalie shots, rollcal ------------------------------------------------------
def test_fmt_status_camera_paused():
    st = {**CAMERA_STATE, "eye": {**CAMERA_STATE["eye"], "paused": True, "picture_age": 2.34},
          "play": {**CAMERA_STATE["play"], "banners": [{"kind": "camera", "text": "CAMERA PAUSED: frozen"}]}}
    lines = ctl.fmt_status(st)
    assert lines[0].startswith("camera CAMERA PAUSED · mode")
    assert lines[1].startswith("CAMERA PAUSED: picture unchanged for 2.3 s · eye 29.6fps")
    assert lines[-1] == "  banner: CAMERA PAUSED: frozen"
    assert "PAUSED" not in "".join(ctl.fmt_status(CAMERA_STATE))


def test_fmt_status_calibration_unverified():
    st = {**CAMERA_STATE, "eye": {**CAMERA_STATE["eye"], "cal": {"state": "suspect", "why": "3 tags shifted"}},
          "play": {**CAMERA_STATE["play"], "banners": [{"kind": "calibration", "text": "CALIBRATION UNVERIFIED: x"}]}}
    lines = ctl.fmt_status(st)
    assert "calib unverified (suspect: 3 tags shifted)" in lines[1] and lines[-1] == "  banner: CALIBRATION UNVERIFIED: x"
    st["eye"]["cal"] = {"state": "unverified"}
    assert "calib unverified err" in ctl.fmt_status(st)[1]
    assert "calib ok" in ctl.fmt_status(CAMERA_STATE)[1]
    assert ctl.SLOW_OPS["eye.recalibrate"] > 13                  # eye.recalibrate blocks up to timeout 8 + 5 s


def test_goalie_summary_line_has_shots():
    s = {"result": "done", "robot": "blue", "conceded": 1, "saved": 3, "shots": 5, "missed": 1, "unclear": 0}
    assert ctl.key_line("goalie", s) == "conceded 1 saved 3 shots 5 missed 1"
    assert ctl.key_line("goalie", {"conceded": 0, "saved": None, "shots": None}) == "conceded 0 saved - shots -"


class RollClient:
    """/ball_track serving three synthetic free rolls (decel 0.3) in two polls."""
    def __init__(self, decel=0.3):
        from fc.tests.test_eye import roll
        pts = []
        for k, v0 in enumerate((0.9, 1.2, 0.7)):
            pts += [[100 + 10 * k + t, x, y] for t, x, y, _ in roll(v0, decel, seed=k)]
        self.chunks, self.posts = [pts[: len(pts) // 2], pts[len(pts) // 2:]], []

    def get(self, path):
        if "since=1e18" in path:
            return {"now": 99.0, "points": []}
        return {"now": 200.0, "points": self.chunks.pop(0) if self.chunks else []}

    def state(self):
        return {"params": {"ball_decel": 0.45}}

    def post(self, path, body):
        self.posts.append((path, body))
        return {"ok": True, "applied": body, "errors": []}


def test_rollcal_fits_and_applies(capsys, monkeypatch):
    monkeypatch.setattr(ctl, "ROLLCAL_POLL_S", 0.0)
    c = RollClient()
    a = ctl.build_parser().parse_args(["rollcal", "--secs", "0.2", "--rolls", "3", "--stop-after", "--apply"])
    a.fn(c, a)
    out = capsys.readouterr().out
    assert "3 roll(s) seen" in out and "ROLLCAL ball_decel 0.3" in out and "now 0.45" in out
    assert "python -m fc.ctl set ball_decel=0.3" in out
    assert c.posts and c.posts[0][0] == "/params" and abs(c.posts[0][1]["ball_decel"] - 0.3) < 0.05


def test_rollcal_without_rolls_fails(capsys, monkeypatch):
    monkeypatch.setattr(ctl, "ROLLCAL_POLL_S", 0.0)
    c = RollClient()
    c.chunks = [[[1.0 + i / 30, 0.0, 0.0] for i in range(60)]]
    a = ctl.build_parser().parse_args(["rollcal", "--secs", "0.05"])
    with pytest.raises(ctl.Fail):
        a.fn(c, a)
    assert "no clean free roll" in capsys.readouterr().out


def test_rollcal_live_against_sim_app(live, capsys, monkeypatch):
    """The sim's rolling_ball scenario through the real /ball_track: the fit lands near sim_ball_decel.

    Synchronised on sim state, not wall-clock sleeps: each roll starts once rollcal is polling or the
    previous ball has stopped, and rollcal ends after 3 rolls (generous --secs as a deadline). The sim
    stamps sightings with its own capture time (+ a fixed offset): the app's default re-stamps them
    with the wall clock at each tick, whose jitter under CPU load biased the fit by > 0.15 m/s^2."""
    app, url = live
    monkeypatch.setattr(ctl, "ROLLCAL_POLL_S", 0.2)
    import threading
    import time
    sim = app.sim
    with app.lock:
        off0 = time.monotonic() - sim.t
        observe = sim.observe
        monkeypatch.setattr(sim, "observe", lambda now=None: observe(sim.t + off0))
    polling, done = threading.Event(), threading.Event()
    ball_track = app.ball_track

    def tracked(since=-math.inf):
        polling.set()
        return ball_track(since)
    monkeypatch.setattr(app, "ball_track", tracked)

    def wait_sim(cond):
        while not cond() and not done.is_set():
            time.sleep(0.02)

    def roll_some():
        polling.wait(60)
        while not done.is_set():
            with app.lock:
                app._reset_sim("rolling_ball")
            wait_sim(lambda: math.hypot(*sim.ball[2:]) == 0.0)   # rolled to a stop
            t_stop = sim.t
            wait_sim(lambda: sim.t > t_stop + 0.5)              # at rest long enough to end the roll
    th = threading.Thread(target=roll_some, daemon=True)
    th.start()
    try:
        rc = ctl.main(["--url", url, "rollcal", "--secs", "120", "--rolls", "3", "--stop-after"])
    finally:
        done.set()
    out = capsys.readouterr().out
    seen = [int(x.split()[0]) for x in out.splitlines() if x.endswith("roll(s) seen")]
    assert rc == 0 and max(seen, default=0) >= 3, out
    fitted = float(out.split("ROLLCAL ball_decel ")[1].split()[0])
    assert abs(fitted - app.params["sim_ball_decel"]) < 0.08, out
    th.join(5)


def test_live_ops_listing_and_generic_op(live, capsys):
    app, url = live
    run = lambda *a: ctl.main(["--url", url, *a])  # noqa: E731
    assert run("ops") == 0
    lines = {ln.split()[0]: ln for ln in capsys.readouterr().out.splitlines()}
    assert "Space" in lines["stop"] and "no match running" in lines["match.end"] and "confirm=true" in lines["robot.ready"]
    assert run("ops", "--json") == 0
    m = json.loads(capsys.readouterr().out)
    assert {o["name"] for o in m["ops"]} == set(m["avail"])
    assert run("op", "match.kickoff") == 0 and json.loads(capsys.readouterr().out)["ok"]
    assert run("op", "match.players", 'robots=["blue"]') == 0 and app.playing == ["blue"]
    capsys.readouterr()
    assert run("op", "match.touch", "delta=3") == 1
    assert '"code":"bad_args"' in capsys.readouterr().out


def test_show_lines_print_countdown_goals_and_full_time():
    prev = {}
    flow = {"phase": "kickoff", "waiting": ["Red to its spot"], "goals": [], "score": {"blue": 0, "red": 0}}
    assert ctl.show_lines(prev, flow, None) == [ctl.SHOW_PHASE["kickoff"], "  waiting for Red to its spot"]
    assert ctl.show_lines(prev, flow, None) == []
    out = []
    for left in (2.9, 2.5, 1.9, 0.95, 0.1):
        out += ctl.show_lines(prev, {**flow, "phase": "countdown", "countdown_left": left}, None)
    assert out == [ctl.BIG[3], ctl.BIG[2], ctl.BIG[1]]
    assert ctl.show_lines(prev, {**flow, "phase": "play", "clock_left": 90}, None) == ["GO!  1:30 left"]
    g = {**flow, "phase": "celebrate", "goals": [{"team": "blue", "clock": 12.3, "n": 1}], "score": {"blue": 1, "red": 0}}
    assert ctl.show_lines(prev, g, None) == ["GOAL BLUE  BLUE 1 - 0 RED  (0:12 played)", "celebration"]
    assert ctl.show_lines(prev, None, {"result": "full_time", "score": {"blue": 1, "red": 0}}) == ["FULL TIME  BLUE 1 - 0 RED"]
    assert prev["ended"]


def test_show_lines_follow_a_free_kick_into_the_kickoff():
    prev = {}
    fk = {"stage": "walk", "kicker": "blue", "goalie": "red", "foot": "right", "result": None, "winner": None}
    base = {"phase": "free_kick", "goals": [], "score": {"blue": 0, "red": 0}, "free_kick": fk}
    assert ctl.show_lines(prev, {**base, "waiting": ["Blue to the free-kick spot"]}, None) == [
        "FREE KICK", "  BLUE walks to the free-kick spot, RED in goal", "  waiting for Blue to the free-kick spot"]
    place = {**base, "free_kick": {**fk, "stage": "place"}}
    out = ctl.show_lines(prev, {**place, "waiting": ["ball at Blue's right paw (9 cm off)"]}, None)
    assert out == ["  PLACE THE BALL at BLUE's right paw", "  waiting for ball at Blue's right paw"]
    assert ctl.show_lines(prev, {**place, "waiting": ["ball at Blue's right paw (4 cm off)"]}, None) == []
    cd = {**base, "free_kick": {**fk, "stage": "countdown"}, "waiting": []}
    assert ctl.show_lines(prev, {**cd, "countdown_left": 0.5}, None) == [ctl.BIG[1]]
    res = {**fk, "stage": "result", "result": "saved", "winner": "red", "why": "ball came back out"}
    assert ctl.show_lines(prev, {**base, "free_kick": res, "waiting": []}, None) == [
        "FREE KICK: SAVED  RED gets the first ball (ball came back out)"]
    ko = {**base, "phase": "kickoff", "free_kick": res, "waiting": []}
    assert ctl.show_lines(prev, ko, None) == [ctl.SHOW_PHASE["kickoff"]]          # the result is said once
    play = {**ko, "phase": "play", "clock_left": 60, "first_ball": {"winner": "red", "loser": "blue", "left_s": 4}}
    assert ctl.show_lines(prev, play, None) == ["GO!  1:00 left", "  RED has the first ball: BLUE waits"]


def test_getup_runs_fcctl_getup_and_explains_refusals(capsys):
    ap = ctl.build_parser()
    c = RealOpsClient("homed", [])
    c.out["getup"] = "".join(json.dumps(x) + "\n" for x in READY_LINES)
    ctl.cmd_getup(c, ap.parse_args(["getup", "blue"]))
    assert c.posts == [("/robot", {"robot": "blue", "op": "getup", "confirm": True})]   # no status, never homes
    assert capsys.readouterr().out.rstrip().endswith("UP blue: ready, rejoining play")
    for at, hint in (("upright", "belly or feet"), ("stack", "ready --home"), ("imu_fault", "check the IMU")):
        c = RealOpsClient("homed", [])
        c.out["getup"] = json.dumps({"phase": "error", "ok": False, "msg": "refused", "at": at, "done": True}) + "\n"
        c.rc = 6
        with pytest.raises(ctl.Fail, match=hint):
            ctl.cmd_getup(c, ap.parse_args(["getup", "blue"]))

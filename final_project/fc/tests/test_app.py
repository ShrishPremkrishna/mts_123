"""App endpoints in-process with the sim source, plus runlog and param validation."""
import json
import threading
import time
import urllib.error
import urllib.request

import pytest

from fc.app import App, serve, validate_params
from fc.runlog import RunLog, list_runs
from pathlib import Path

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's config/field.json

CFG = Path(__file__).resolve().parents[1] / "config"


def test_runlog_writes_and_never_blocks(tmp_path):
    run = RunLog("unit", {"a": 1}, {"robot": "blue"}, root=tmp_path)
    t0 = time.perf_counter()
    for i in range(2000):
        run.event({"w": {"x": 1.23456789, "i": i}})
    assert time.perf_counter() - t0 < 0.5          # queue only, no disk wait
    s = run.finish({"result": "ok"})
    lines = (run.dir / "events.jsonl").read_text().splitlines()
    assert len(lines) == 2000 and json.loads(lines[0])["w"]["x"] == 1.235
    assert json.loads((run.dir / "params.json").read_text())["params"] == {"a": 1}
    assert json.loads((run.dir / "summary.json").read_text())["result"] == "ok" == s["result"]
    assert list_runs(tmp_path)[0]["summary"]["test"] == "unit"


def test_validate_params():
    cur = {"max_vx": 0.3, "role_mode": "auto", "loop_hz": 30, "flag": True, "name": "x"}
    ok, err = validate_params(cur, {"max_vx": 0.4, "role_mode": "attack", "loop_hz": 20})
    assert ok == {"max_vx": 0.4, "role_mode": "attack", "loop_hz": 20} and not err
    ok, err = validate_params(cur, {"max_vx": 1.6, "role_mode": "fly", "nope": 1, "flag": 1, "name": 3, "loop_hz": "x"})
    assert ok == {} and len(err) == 6


@pytest.fixture
def server(tmp_path):
    app = App("sim", dry_run_ops=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    app.start()
    srv = serve(app, "127.0.0.1", 0)
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    assert wait(lambda: app.world is not None and len(app.world.robots) == 2, 3)  # sim latency
    yield app, base
    app.close()
    threading.Thread(target=srv.shutdown, daemon=True).start()   # it waits up to 0.5 s for the serve loop


def get(base, path):
    with urllib.request.urlopen(base + path, timeout=5) as r:
        return r.status, r.read()


def post(base, path, body):
    req = urllib.request.Request(base + path, json.dumps(body).encode(), {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def state(base):
    return json.loads(get(base, "/state")[1])


def wait(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_state_ui_and_params(server):
    app, base = server
    code, html = get(base, "/")
    assert code == 200 and b"Pupper FC" in html
    s = state(base)
    assert s["mode"] == "idle" and s["source"] == "sim" and set(s["active"]) == {"blue", "red"}
    assert s["world"]["robots"] and "max_vx" in s["params"] and s["truth"]["robots"]
    assert s["loop"]["hz"] > 10
    code, r = post(base, "/params", {"max_vx": 0.25})
    assert code == 200 and app.params["max_vx"] == 0.25
    code, r = post(base, "/params", {"max_vx": 1.6})                  # above the hard ceiling
    assert code == 400 and app.params["max_vx"] == 0.25
    code, r = post(base, "/preset", {"op": "save", "name": "slow"})
    assert code == 200
    post(base, "/params", {"max_vx": 0.2})
    code, r = post(base, "/preset", {"op": "load", "name": "slow"})
    assert code == 200 and app.params["max_vx"] == 0.25 and "slow" in state(base)["presets"]
    assert post(base, "/preset", {"op": "save", "name": "../x"})[0] == 400


def test_go_runs_the_coach_for_two_playing_robots(server):
    app, base = server
    assert post(base, "/action", {"action": "go"})[0] == 200        # free play, role_mode auto, both robots playing
    assert wait(lambda: all(d.get("task") for d in state(base)["debug"].values()), 3)
    assert {app.tasks[k]["coach_task"] for k in app.tasks} & {"attack", "challenge"}   # one of them plays the ball
    post(base, "/action", {"action": "stop"})
    app.playing = ["blue"]                                            # one robot (vs a human): no coach, solo rules
    assert post(base, "/action", {"action": "go"})[0] == 200
    assert wait(lambda: state(base)["debug"].get("blue", {}).get("solo") == 1, 3)
    assert app.tasks == {} and "task" not in state(base)["debug"]["blue"]
    post(base, "/action", {"action": "stop"})


def test_coach_error_is_logged_once_and_the_match_goes_on(server):
    app, base = server
    assert post(base, "/action", {"action": "go"})[0] == 200
    assert wait(lambda: app.tasks, 3)

    def boom(world, params):
        raise ValueError("coach bug")
    app.coach.update = boom
    assert wait(lambda: app.tasks == {} and all(d.get("solo") == 1 for d in state(base)["debug"].values()), 3)
    time.sleep(0.3)                                                   # many ticks with the same error
    errs = [e for e in app.events if "coach error" in e["msg"]]
    assert len(errs) == 1 and "ValueError" in errs[0]["msg"] and app.mode == "play" and app.loop_stats["hz"] > 10
    post(base, "/action", {"action": "stop"})


def test_coach_runs_only_when_every_playing_robot_is_auto(server):
    from fc.play import MatchFlow
    app, base = server
    with app.lock:                                                    # the loop waits: one consistent world
        mode, test, flow = app.mode, app.test, app.flow
        try:
            app.mode, app.playing = "play", ["blue", "red"]
            assert app._coach_tasks(app.world)                       # both auto: the Coach assigns tasks
            app.params["role_mode"] = "attack"
            assert app._coach_tasks(app.world) == {}
            app.params["role_mode"] = "auto"
            app.mode, app.test = "match", {"name": "match", "flow": True}
            app.flow = MatchFlow([app.cfg[r] for r in app.playing], app.field, time.monotonic())
            assert app._coach_tasks(app.world)
            app.flow.roles["red"] = "defend"                          # a forced job: no Coach for either robot
            assert app._coach_tasks(app.world) == {}
        finally:
            app.mode, app.test, app.flow = mode, test, flow


def test_go_stop_and_push_ball_run(server):
    app, base = server
    assert post(base, "/action", {"action": "go"})[0] == 200
    assert wait(lambda: any(abs(c["vx"]) + abs(c["wz"]) > 0 for c in state(base)["cmds"].values()), 3)
    post(base, "/action", {"action": "stop"})
    s = state(base)
    assert s["mode"] == "idle" and s["last_summary"]["result"] == "stopped"
    assert wait(lambda: all(c["vx"] == c["vy"] == c["wz"] == 0 for c in state(base)["cmds"].values()), 1)
    code, r = post(base, "/action", {"action": "test", "test": "push_ball", "robot": "blue"})
    assert code == 200
    run_dir = r["run"]
    time.sleep(1.0)
    assert state(base)["mode"] == "push_ball"
    post(base, "/action", {"action": "stop"})
    assert wait(lambda: (app.runs_root / run_dir.split("/")[-1] / "summary.json").exists(), 6)
    runs = json.loads(get(base, "/runs")[1])
    assert {r["summary"]["test"] for r in runs if r["summary"]} >= {"play", "push_ball"}
    events = (app.runs_root / run_dir.split("/")[-1] / "events.jsonl").read_text().splitlines()
    assert len(events) > 15 and "w" in json.loads(events[1])


def test_goto_reports_error(server):
    app, base = server
    s = state(base)
    p = s["world"]["robots"]["red"]
    target = [p["x"] - 0.4, p["y"] + 0.2]
    post(base, "/params", {"test_timeout_s": 25})
    assert post(base, "/action", {"action": "test", "test": "goto", "robot": "red", "target": target})[0] == 200
    assert wait(lambda: state(base)["mode"] == "idle", 30)
    ls = state(base)["last_summary"]
    assert ls["result"] in ("reached", "timeout") and ls["pos_err_m"] is not None
    assert ls["result"] == "reached", ls


def test_drive_teleop_and_deadman(server):
    app, base = server
    assert post(base, "/action", {"action": "teleop", "robot": "blue", "vx": 1})[0] == 400  # not in drive
    post(base, "/action", {"action": "test", "test": "drive", "robot": "blue"})
    post(base, "/action", {"action": "teleop", "robot": "blue", "vx": 1, "wz": -1})
    time.sleep(0.1)
    c = state(base)["cmds"]["blue"]
    assert 0 < c["vx"] < app.params["max_vx"]                    # rate-limited like the brain (accel_vx)
    keep = lambda: post(base, "/action", {"action": "teleop", "robot": "blue", "vx": 1, "wz": -1})  # noqa: E731
    assert wait(lambda: keep() and state(base)["cmds"]["blue"]["vx"] == pytest.approx(app.params["max_vx"]), 2)
    c = state(base)["cmds"]["blue"]
    assert c["wz"] == pytest.approx(-app.params["max_wz"])
    assert state(base)["cmds"]["red"]["vx"] == 0
    time.sleep(app.params["teleop_timeout_s"] + 0.1)             # no key updates -> an ordinary stop: ramps down
    assert 0 < state(base)["cmds"]["blue"]["vx"] < app.params["max_vx"]
    assert wait(lambda: state(base)["cmds"]["blue"]["vx"] == 0, 2)
    post(base, "/action", {"action": "stop"})


def test_robot_ops_dry_run(server):
    app, base = server
    code, r = post(base, "/robot", {"robot": "blue", "op": "start"})
    assert code == 400 and "confirm" in r["error"]                 # homing needs confirmation
    code, r = post(base, "/robot", {"robot": "blue", "op": "start", "confirm": True})
    assert code == 200 and "fcctl.sh start stock --confirm" in r["cmd"] and r["cmd"].startswith("echo DRY-RUN")
    assert wait(lambda: not state(base)["ops"]["blue"]["running"], 3)
    assert "DRY-RUN" in state(base)["ops"]["blue"]["out"]
    red_host = next(r for r in json.load(open(CFG / "robots.json")) if r["id"] == "red")["host"]
    assert post(base, "/robot", {"robot": "red", "op": "status"})[0] == (200 if red_host else 400)  # no host = refused
    code, r = post(base, "/robot", {"robot": "blue", "op": "stage"})
    assert code == 200 and "stage.sh mts" in r["cmd"]


def test_bad_requests(server):
    app, base = server
    assert post(base, "/action", {"action": "fly"})[0] == 400
    assert post(base, "/action", {"action": "test", "test": "nope"})[0] == 400
    assert post(base, "/action", {"action": "test", "test": "goto", "robot": "blue"})[0] == 400
    assert post(base, "/nope", {})[0] == 404
    assert get(base, "/state")[0] == 200


# ---- security hardening ------------------------------------------------------------------
def raw_post(base, path, body: bytes, headers: dict):
    req = urllib.request.Request(base + path, body, headers)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def test_post_needs_json_content_type(server):
    app, base = server
    before = app.params["max_vx"]
    body = json.dumps({"max_vx": 0.21}).encode()
    assert raw_post(base, "/params", body, {}) == 403                                  # no content type
    assert raw_post(base, "/params", body, {"Content-Type": "text/plain"}) == 403      # CSRF-able "simple" type
    assert app.params["max_vx"] == before
    assert raw_post(base, "/params", body, {"Content-Type": "application/json; charset=utf-8"}) == 200


def test_post_rejects_foreign_origin(server):
    app, base = server
    port = base.rsplit(":", 1)[1]
    body = json.dumps({"action": "go"}).encode()
    ctype = {"Content-Type": "application/json"}
    for bad in ("http://evil.example", f"http://evil.example:{port}", "null", f"http://127.0.0.1:{int(port) + 1}"):
        assert raw_post(base, "/action", body, {**ctype, "Origin": bad}) == 403, bad
    assert app.mode == "idle"
    for good in (f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
        assert raw_post(base, "/action", body, {**ctype, "Origin": good}) == 200
    post(base, "/action", {"action": "stop"})


@pytest.fixture
def live_ops(tmp_path, monkeypatch):
    """App with real (not dry-run) robot ops and subprocess.run recorded instead of executed."""
    import fc.app as fcapp
    calls = []

    def fake_run(cmd, **kw):
        calls.append(cmd)
        return fcapp.subprocess.CompletedProcess(cmd, 0, "{}\n", "")

    monkeypatch.setattr(fcapp.subprocess, "run", fake_run)
    monkeypatch.setattr(fcapp.subprocess, "Popen", lambda *a, **k: calls.append(a) or pytest.fail("Popen"))
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    yield app, calls
    app.close()


def test_bad_robot_op_args_never_spawn(live_ops):
    app, calls = live_ops
    for bad in ("stock; reboot", "$(reboot)", "../stock", "nope", "stock ", 7):
        r = app.robot_op({"robot": "blue", "op": "start", "confirm": True, "profile": bad})
        assert not r["ok"], bad
    for bad in ("5; reboot", 0, 901, 2.5, True, "5"):
        assert not app.robot_op({"robot": "blue", "op": "imu_test", "seconds": bad})["ok"], bad
    assert not app.robot_op({"robot": "blue", "op": "rm -rf"})["ok"]
    assert not app.robot_op({"robot": "blue", "op": "status", "host": "evil"})["cmd"].count("evil")
    assert wait(lambda: calls, 2)
    assert len(calls) == 1 and "evil" not in " ".join(calls[0])                         # host only from robots.json


def test_robot_op_remote_args_are_quoted(live_ops):
    app, calls = live_ops
    from dataclasses import replace
    blue = app.cfg["blue"]
    for bad_host in ("pi; reboot", "-oProxyCommand=x"):                                 # even a bad config is refused
        app.cfg["blue"] = replace(blue, host=bad_host)
        assert not app.robot_op({"robot": "blue", "op": "status"})["ok"]
    app.cfg["blue"] = blue
    assert app.robot_op({"robot": "blue", "op": "imu_test", "seconds": 7})["ok"]
    assert wait(lambda: calls, 2)
    assert calls[0][-3:] == ["--", "mts", "bash ~/fc-v1/robot/fcctl.sh imu-test 7"]
    assert not calls[1:]


# ---- 2026-11-23 review fixes ------------------------------------------------------------
import math  # noqa: E402
from dataclasses import replace  # noqa: E402

import fc.app as fcapp  # noqa: E402
from fc.app import analyze_deadman, analyze_step, load_robot_config  # noqa: E402
from fc.runlog import Metrics  # noqa: E402


def test_no_stub_fallback():
    """A broken brain/sim import must stop the app, never fall back to a stand-in."""
    assert not hasattr(fcapp, "_StubBrain") and not hasattr(fcapp, "_StubSim") and not hasattr(fcapp, "_go_to")
    assert fcapp.shape.__module__ == "fc.brain"


def test_stop_never_refused_and_start_timeout(live_ops, monkeypatch):
    app, calls = live_ops
    seen = []
    monkeypatch.setattr(app, "_run_op", lambda rid, state, cmd, timeout: seen.append((state["op"], timeout)))
    assert app.robot_op({"robot": "blue", "op": "start", "confirm": True})["ok"]
    assert app.ops["blue"]["running"]                                        # start still running (fake never ends)
    assert not app.robot_op({"robot": "blue", "op": "status"})["ok"]          # others wait
    assert app.robot_op({"robot": "blue", "op": "stop"})["ok"]                # stop always goes
    assert app.robot_op({"robot": "blue", "op": "stop"})["ok"]                # even over another stop
    assert seen[0] == ("start", 180) and seen[1][0] == "stop"


def test_walker_ops_wait_for_a_background_battery_read(live_ops, monkeypatch):
    """Home / Ready / Re-arm / Get up start only after an in-flight background battery read on that robot ends
    (bounded by BATTERY_WAIT_S); stop never waits."""
    import threading
    app, _ = live_ops
    started = []
    monkeypatch.setattr(app, "_run_op", lambda rid, state, cmd, timeout: started.append(state["op"]))
    monkeypatch.setattr(app, "_run_stream", lambda rid, state, cmd, timeout: started.append(state["op"]))

    def wait_for(n, limit=2.0):
        t0 = time.monotonic()
        while len(started) < n and time.monotonic() - t0 < limit:
            time.sleep(0.01)

    reading = app._batt_reading["blue"] = threading.Event()
    assert app.robot_op({"robot": "blue", "op": "getup", "confirm": True})["ok"]
    time.sleep(0.15)
    assert started == []                                   # the read is still running: Get up waits
    reading.set()
    wait_for(1)
    assert started == ["getup"]
    app.ops.pop("blue")
    app._batt_reading["blue"] = threading.Event()          # a read that never ends: the op goes after the bound
    monkeypatch.setattr(fcapp, "BATTERY_WAIT_S", 0.05)
    assert app.robot_op({"robot": "blue", "op": "start", "confirm": True})["ok"]
    wait_for(2)
    assert started == ["getup", "start"]
    monkeypatch.setattr(fcapp, "BATTERY_WAIT_S", 60.0)
    assert app.robot_op({"robot": "blue", "op": "stop"})["ok"]
    wait_for(3, 0.5)
    assert started[-1] == "stop"                           # stop never waits for a battery read


def test_imu_test_options_quoted(live_ops):
    app, calls = live_ops
    assert app.robot_op({"robot": "blue", "op": "imu_test", "seconds": 600, "mode": "bno", "condition": "unpowered"})["ok"]
    assert wait(lambda: calls, 2)
    assert calls[0][-1] == "bash ~/fc-v1/robot/fcctl.sh imu-test 600 --mode bno --condition unpowered"
    assert not app.robot_op({"robot": "blue", "op": "imu_test", "seconds": 5, "mode": "x; reboot"})["ok"]
    assert not app.robot_op({"robot": "blue", "op": "imu_test", "seconds": 5, "condition": "a b"})["ok"]


class FakeLink:
    """Stand-in Link for a sim-source App: only status/acks matter (sim mode never sends)."""

    def __init__(self):
        self.st = {"blue": {"imu": {"level": "ok"}, "sent": 0, "acks": 0, "profile": "stock", "imu_hold": False,
                            "hold": None, "mux_ok": True, "auth": "ok"}}
        self.stops = 0

    def status(self):
        return {k: dict(v) for k, v in self.st.items()}

    def drain_acks(self):
        return [{"r": "blue", "ack": 1, "rtt": 9.0}]

    def stop_all(self):
        self.stops += 1

    def send(self, cmds):
        pass

    def close(self):
        pass


def test_imu_bad_stops_robot_and_ends_test(server):
    app, base = server
    fake = app.link = FakeLink()
    code, r = post(base, "/action", {"action": "test", "test": "push_ball", "robot": "blue"})
    assert code == 200
    run = app.runs_root / r["run"].split("/")[-1]
    time.sleep(0.8)
    fake.st["blue"]["imu"] = {"level": "bad", "reasons": ["tilt 12.0 deg at zero command"]}
    assert wait(lambda: state(base)["mode"] == "idle", 2)
    s = state(base)
    assert s["last_summary"]["result"] == "imu_bad" and s["imu_bad"] == ["blue"]   # halted: hard zero that same tick
    assert s["cmds"]["blue"]["vx"] == 0 and s["cmds"]["blue"]["tag"] in ("imu_bad", "idle")
    assert post(base, "/action", {"action": "test", "test": "drive", "robot": "blue"})[0] == 400   # refused while bad
    assert wait(lambda: (run / "summary.json").exists(), 6)
    lines = [json.loads(x) for x in (run / "events.jsonl").read_text().splitlines()]
    assert any("IMU BAD" in str(x.get("ev", "")) for x in lines)
    lk = [x["lk"]["blue"] for x in lines if "lk" in x]
    assert lk and lk[0]["imu_hold"] is False and lk[0]["mux_ok"] is True and lk[0]["profile"] == "stock"
    summ = json.loads((run / "summary.json").read_text())
    assert summ["result"] == "imu_bad" and summ["metrics"]["robots"]["blue"]["imu_worst"] == "bad"
    fake.st["blue"]["imu"] = {"level": "ok"}
    assert wait(lambda: state(base)["imu_bad"] == [], 1)


def test_mux_lost_stops_robot_and_ends_test(server):
    app, base = server
    fake = app.link = FakeLink()
    assert post(base, "/action", {"action": "go"})[0] == 200
    time.sleep(0.3)
    fake.st["blue"].update(mux_ok=False, hold="no_cmd_vel_publisher")
    assert wait(lambda: state(base)["mode"] == "idle", 2)
    s = state(base)
    assert s["last_summary"]["result"] == "mux_lost" and s["mux_lost"] == ["blue"]
    assert s["last_summary"]["hold"] == {"blue": "no_cmd_vel_publisher"} and s["cmds"]["blue"]["vx"] == 0
    assert post(base, "/action", {"action": "test", "test": "step", "robot": "blue", "vx": 0.1})[0] == 400
    assert post(base, "/action", {"action": "test", "test": "step", "robot": "red", "vx": 0.1})[0] == 200
    post(base, "/action", {"action": "stop"})
    fake.st["blue"].update(mux_ok=True, hold=None)
    assert wait(lambda: state(base)["mux_lost"] == [], 1)


def test_step_pipeline_in_sim(server):
    app, base = server
    # The app steps the sim a fixed 1/loop_hz per tick, but stamps commands with the wall clock: on a starved CPU
    # (nice 19, full suite) late ticks lose sim time and the robot walks less than commanded (gain 0.45 at 0.54 sim
    # s per wall s; 0.91 unloaded). Divide that out so the check is about the step analysis, not the CPU.
    clock = {"sim": 0.0, "t": []}
    real_step = app.sim.step

    def step(cmds, dt):
        clock["sim"] += dt
        clock["t"].append(time.monotonic())
        real_step(cmds, dt)
    app.sim.step = step
    code, r = post(base, "/action", {"action": "test", "test": "step", "robot": "blue", "vx": 0.2, "seconds": 1.5})
    assert code == 200
    assert wait(lambda: state(base)["mode"] == "idle", 8)
    ls = state(base)["last_summary"]
    assert ls["result"] == "done", ls
    assert ls["cmd"] == [0.2, 0.0, 0.0] and 0.15 < ls["cmd_dist_m"] < 0.35
    sim_per_wall = clock["sim"] / (clock["t"][-1] - clock["t"][0])
    assert 0.5 < ls["gain_lin"] / min(sim_per_wall, 1.0) < 1.5, (ls["gain_lin"], sim_per_wall)
    assert ls["latency_s"] is not None and abs(ls["heading_bias_deg"]) < 20
    m = ls["metrics"]
    assert m["time_s"] > 3 and m["robots"]["blue"]["path_m"] > 0.1 and "fast_reversals" in m["robots"]["blue"]
    assert post(base, "/action", {"action": "test", "test": "step", "robot": "blue"})[0] == 400        # all zero
    assert post(base, "/action", {"action": "test", "test": "step", "robot": "blue", "vx": "x"})[0] == 400


def test_deadman_pipeline_in_sim(server):
    app, base = server
    code, _ = post(base, "/action", {"action": "test", "test": "deadman", "robot": "blue", "vx": 0.15, "mute_s": 1.5})
    assert code == 200
    assert wait(lambda: state(base)["test"] and state(base)["test"].get("phase") == "mute", 4)
    assert wait(lambda: state(base)["mode"] == "idle", 4)
    ls = state(base)["last_summary"]
    assert ls["result"] == "stopped" and ls["emulated"], ls
    assert 0.1 <= ls["stop_time_s"] <= 1.0 and ls["speed_before"] > 0.05


def test_goto_uses_brain_goto_mode(server):
    app, base = server
    p = state(base)["world"]["robots"]["blue"]
    post(base, "/action", {"action": "test", "test": "goto", "robot": "blue", "target": [p["x"] + 0.3, p["y"]]})
    assert wait(lambda: (state(base)["debug"].get("blue") or {}).get("role") == "goto", 2)
    post(base, "/action", {"action": "stop"})


def test_presets_load_on_base_and_are_recorded(server, tmp_path):
    app, base = server
    app.presets_dir.mkdir(parents=True, exist_ok=True)
    (app.presets_dir / "slowx.json").write_text(json.dumps({"_note": "n", "max_vx": 0.15}))
    (app.presets_dir / "turny.json").write_text(json.dumps({"_profile": "stock", "max_wz": 0.5}))
    assert post(base, "/preset", {"op": "load", "name": "slowx"})[0] == 200
    assert post(base, "/preset", {"op": "load", "name": "turny"})[0] == 200
    s = state(base)
    assert s["params"]["max_wz"] == 0.5 and s["params"]["max_vx"] == app.base_params["max_vx"]   # no stacking
    assert s["preset"] == {"name": "turny", "modified": [], "profile": "stock", "note": "", "stack": {}}
    post(base, "/params", {"max_vy": 0.1})
    assert state(base)["preset"]["modified"] == ["max_vy"]
    code, r = post(base, "/action", {"action": "test", "test": "push_ball", "robot": "blue"})
    meta = json.loads((app.runs_root / r["run"].split("/")[-1] / "params.json").read_text())
    assert meta["preset"] == "turny" and meta["preset_modified"] == ["max_vy"] and meta["preset_profile"] == "stock"
    post(base, "/action", {"action": "stop"})
    post(base, "/preset", {"op": "save", "name": "mine"})
    saved = json.loads((app.presets_dir / "mine.json").read_text())
    assert saved == {"_profile": "stock", "max_vy": 0.1, "max_wz": 0.5}                         # only changed keys
    assert post(base, "/preset", {"op": "base"})[0] == 200
    assert state(base)["preset"]["name"] is None and app.params == app.base_params


def test_shipped_presets_validate():
    from fc.brain import DEFAULTS
    from fc.core import load_params
    base = {**fcapp.PARAM_FALLBACKS, **DEFAULTS, **load_params()}
    names = sorted(p.stem for p in fcapp.PRESETS.glob("*.json"))
    assert names == ["gallop", "play", "slow"]   # gallop = play + gait_mode gallop (test_gait_mode)
    for n in names:
        data = json.loads((fcapp.PRESETS / f"{n}.json").read_text())
        ok, err = fcapp.validate_params(base, {k: v for k, v in data.items() if not k.startswith("_")})
        assert not err, (n, err)


def test_robot_config_allows_udp_host(tmp_path):
    p = tmp_path / "robots.json"
    p.write_text(json.dumps([{"id": "blue", "team": "blue", "tag": 10, "host": "mts", "profile": "stock",
                              "udp_host": "192.168.1.42"}]))
    robots, udp = load_robot_config(p)
    assert robots[0].host == "mts" and udp == {"blue": "192.168.1.42"}


# ---- pure analysis ----------------------------------------------------------------------
def _walk(gain=0.8, lag=0.25, v=0.2, t_on=1.0, t_off=3.0, yaw=0.3, walk_dir=0.3, fps=30, t_end=4.5):
    """Synthetic step: commands at 30 Hz from t=0; the robot follows gain*cmd delayed by lag,
    walking along walk_dir while its tag reads yaw."""
    sent = [(i / 30, v if t_on <= i / 30 < t_off else 0.0, 0.0, 0.0) for i in range(int(t_end * 30))]
    obs, s = [], 0.0
    for i in range(int(t_end * fps)):
        t = i / fps
        s = gain * v * max(0.0, min(t - lag, t_off) - t_on) if t - lag > t_on else 0.0
        obs.append((t, 1.0 + s * math.cos(walk_dir), 0.5 + s * math.sin(walk_dir), yaw))
    return obs, sent


def test_analyze_step_recovers_gain_lag_and_bias():
    obs, sent = _walk(walk_dir=0.3 + math.radians(7))
    r = analyze_step(obs, [c for c in sent if c[0] >= 1.0], 1.0, 3.0, [0.2, 0.0, 0.0])
    assert r["result"] == "done"
    assert r["gain_lin"] == pytest.approx(0.8, abs=0.03) and r["latency_s"] == pytest.approx(0.25, abs=0.04)
    assert r["heading_bias_deg"] == pytest.approx(7.0, abs=0.5) and r["pass"]["bias"] is False
    assert r["onset_s"] == pytest.approx(0.35, abs=0.1)
    still, sent2 = _walk(gain=0.0)
    assert analyze_step(still, [c for c in sent2 if c[0] >= 1.0], 1.0, 3.0, [0.2, 0, 0])["result"] == "no_motion"


def test_analyze_step_turn():
    sent = [(i / 30, 0.0, 0.0, 0.5 if 1.0 <= i / 30 < 3.0 else 0.0) for i in range(135)]
    obs = []
    for i in range(135):
        t = i / 30
        a = 0.9 * 0.5 * max(0.0, min(t - 0.3, 3.0) - 1.0) if t - 0.3 > 1.0 else 0.0
        obs.append((t, 0.0, 0.0, math.atan2(math.sin(3.0 + a), math.cos(3.0 + a))))   # wraps through pi
    r = analyze_step(obs, [c for c in sent if c[0] >= 1.0], 1.0, 3.0, [0, 0, 0.5])
    assert r["gain_wz"] == pytest.approx(0.9, abs=0.03) and r["latency_s"] == pytest.approx(0.3, abs=0.04)


def test_analyze_deadman():
    obs = []
    for i in range(120):                      # 0.1 m/s until 2.3 s, then rest (mute at 2.0 s)
        t = i / 30
        obs.append((t, 0.1 * min(t, 2.3), 0.0, 0.0))
    r = analyze_deadman(obs, 2.0)
    assert r["result"] == "stopped" and r["stop_time_s"] == pytest.approx(0.3, abs=0.12) and r["pass"]
    assert r["coast_m"] == pytest.approx(0.03, abs=0.005) and r["speed_before"] == pytest.approx(0.1, abs=0.005)
    import random
    rnd = random.Random(1)
    noisy = [(t, x + rnd.gauss(0, 0.01), y + rnd.gauss(0, 0.01), 0.0) for t, x, y, _ in obs]   # sim-like 1 cm noise
    assert analyze_deadman(noisy, 2.0)["stop_time_s"] == pytest.approx(0.3, abs=0.12)
    moving = [(i / 30, 0.1 * i / 30, 0.0, 0.0) for i in range(120)]
    assert analyze_deadman(moving, 2.0)["result"] == "still_moving"
    assert analyze_deadman([(i / 30, 0.0, 0.0, 0.0) for i in range(120)], 2.0)["result"] == "never_moved"


def test_metrics_counts():
    from fc.core import Pose, RobotObs, World
    m = Metrics(["blue"], 0.0, 0, {"blue": {"sent": 10, "acks": 10}})
    for i in range(60):
        t = i / 30
        w = World(t, None, {"blue": RobotObs("blue", Pose(0.01 * i, 0, 0), t)})
        wz = 0.5 if (i // 10) % 2 == 0 else -0.5                      # reversal every 1/3 s
        m.tick(t, w, {"blue": (0.0 if i > 50 else 0.2, 0, wz if i < 40 else 1.0, "stale" if 20 <= i < 25 else "x")}, 0.5,
               {"blue": {"imu": {"level": "warn" if i == 7 else "ok"}}}, [{"r": "blue", "rtt": float(i)}])
    s = m.summary(2.0, 3, {"blue": {"sent": 70, "acks": 67}})["robots"]["blue"]
    assert s["path_m"] == pytest.approx(0.59, abs=1e-6) and s["stale_stops"] == 1 and s["wz_reversals"] == 4
    assert s["fast_reversals"] == 3 and s["imu_worst"] == "warn" and s["loss"] == pytest.approx(0.05)
    assert s["rtt_p95_ms"] == 57.0 and s["spin_frac"] == pytest.approx(9 / 60, abs=1e-3)


def test_eye_reads_mount_knobs_live():
    """eye_* edits apply on the next frame: no restart. Needs OpenCV (.venv-fc); skipped otherwise."""
    pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    from fc.core import load_field
    from fc.eye import Eye
    robots, _ = load_robot_config()
    params = {**fcapp.PARAM_FALLBACKS}
    eye = Eye(load_field(TEST_FIELD), robots, params, source="recorded.mov")   # not started: no camera opened
    c = np.array([[0.1, 0.6], [0.1, 0.4], [-0.1, 0.4], [-0.1, 0.6]])  # tag top edge points +x
    x, y, yaw = eye.tag_pose(c, eye.mount())
    assert yaw == pytest.approx(0.0) and x == pytest.approx(-0.065) and y == pytest.approx(0.5)
    params["eye_yaw_offset_deg"] = -180.0
    params["eye_tag_offset_x"] = 0.0
    x, y, yaw = eye.tag_pose(c, eye.mount())
    assert abs(yaw) == pytest.approx(math.pi) and x == pytest.approx(0.0)

    class P:
        reasons = []

        def invalidate_calibration(self, why):
            self.reasons.append(why)

    eye.perc = P()
    eye._apply_floor_size(eye.mount()["floor_size"])
    assert not eye.perc.reasons
    params["eye_floor_size"] = 0.17
    eye._apply_floor_size(eye.mount()["floor_size"])
    assert eye.cfg["tags"]["floor_size"] == 0.17 and eye.perc.reasons == ["eye_floor_size changed"]


def test_loop_error_ends_test(server, monkeypatch):
    app, base = server
    post(base, "/action", {"action": "go"})
    monkeypatch.setattr(app, "_check_test", lambda w, n: 1 / 0)
    assert wait(lambda: state(base)["mode"] == "idle", 2)
    assert state(base)["last_summary"]["result"] == "loop_error"


def test_step_edge_abort_reports(server):
    app, base = server
    app.field = replace(app.field, length=0.2, width=0.2)      # every pose is "outside" -> edge abort
    post(base, "/action", {"action": "test", "test": "step", "robot": "blue", "vx": 0.2, "seconds": 1})
    assert wait(lambda: state(base)["mode"] == "idle", 4)
    assert state(base)["last_summary"]["result"] == "edge"


# ---- Play screen, match flow, ready/down ops, feeds (2026-11-23) --------------------------
def test_play_and_ops_pages(server):
    app, base = server
    code, html = get(base, "/")                              # one operator screen (Dec 2): "/" is Play
    assert code == 200 and b"Pupper FC" in html and b"match.play_here" in html and b"match.pause" in html
    for old in ("/play", "/home"):                           # old links land on the same screen
        assert get(base, old) == (200, html)
    code, html = get(base, "/ops")
    assert code == 200 and b"Pupper FC v1" in html
    for page in ("/", "/play"):                              # Space/Esc bound inline to fixed endpoints, no manifest needed
        html = get(base, page)[1].decode()
        assert html.index("FC_SAFETY_KEYS") < html.index('type="module"')
        assert '{ action: "stop" }' in html and '{ action: "estop", robot: null }' in html
    p = state(base)["play"]
    assert p["flow"] is None and p["playing"] == ["blue", "red"] and p["variants"][0] == ["blue", "red"]
    assert p["robots"]["blue"]["health"]["level"] in ("ok", "warn") and p["robots"]["blue"]["cam"] is None
    with pytest.raises(urllib.error.HTTPError) as e:
        get(base, "/view.jpg")                                   # sim: no camera frame
    assert e.value.code == 404
    for f in ("tokens.css", "ui.css", "kit.js", "pitch.js", "robots.js", "feeds.js"):     # the UI kit is served, nothing else under /kit
        code, body = get(base, "/kit/" + f)
        assert code == 200 and body
    assert p["robots"]["blue"]["ready"] is True                 # sim robots on the field are ready
    for bad in ("/kit/../app.py", "/kit/nope.js", "/kit/kit.py"):
        with pytest.raises(urllib.error.HTTPError) as e:
            get(base, bad)
        assert e.value.code == 404


def test_flow_match_kickoff_pause_touch_variant(server):
    app, base = server
    post(base, "/params", {"countdown_s": 0.3, "ball_settle_s": 0.3})
    assert post(base, "/action", {"action": "pause"})[0] == 400                 # no match yet
    code, r = post(base, "/action", {"action": "kickoff"})
    assert code == 200 and state(base)["play"]["flow"]["phase"] == "kickoff"
    run = app.runs_root / r["run"].split("/")[-1]
    assert wait(lambda: (state(base)["debug"].get("blue") or {}).get("role") == "goto", 2)
    assert wait(lambda: state(base)["play"]["flow"]["phase"] == "play", 25), state(base)["play"]["flow"]
    assert wait(lambda: any(abs(c["vx"]) + abs(c["wz"]) > 0 for c in state(base)["cmds"].values()), 3)
    assert post(base, "/action", {"action": "pause"})[0] == 200
    assert state(base)["play"]["flow"]["phase"] == "paused"
    assert wait(lambda: all(c["vx"] == c["wz"] == 0 for c in state(base)["cmds"].values()), 0.5)
    assert post(base, "/action", {"action": "touch"})[1]["touches"] == 1
    assert post(base, "/action", {"action": "touch", "delta": 5})[0] == 400
    assert post(base, "/action", {"action": "job", "robot": "red", "job": "defend"})[0] == 200
    assert post(base, "/action", {"action": "job", "robot": "red", "job": "fly"})[0] == 400
    assert post(base, "/action", {"action": "pause"})[0] == 400                    # strict: no toggle
    assert post(base, "/action", {"action": "resume"})[1]["phase"] == "countdown"
    assert state(base)["play"]["ticker"]                                           # decisions narrated
    code, r = post(base, "/action", {"action": "variant"})
    assert code == 200 and r["playing"] == ["blue"]
    s = state(base)
    assert s["play"]["flow"]["playing"] == ["blue"] and s["play"]["flow"]["roles"] == {"blue": "attack"}
    assert wait(lambda: state(base)["cmds"]["red"]["tag"] == "benched", 1)
    assert post(base, "/action", {"action": "variant", "playing": ["nope"]})[0] == 400
    assert post(base, "/action", {"action": "end"})[0] == 200
    s = state(base)
    assert s["play"]["flow"] is None and s["play"]["last_match"]["result"] == "ended"
    assert s["play"]["last_match"]["touches"] == 1 and s["mode"] == "idle"
    assert post(base, "/action", {"action": "variant", "playing": ["blue", "red"]})[1]["playing"] == ["blue", "red"]
    assert wait(lambda: (run / "summary.json").exists(), 6)
    lines = [json.loads(x) for x in (run / "events.jsonl").read_text().splitlines()]
    assert any(x.get("m", {}).get("phase") == "play" for x in lines) and any("tk" in x for x in lines)


def test_ready_and_down_ops(server):
    app, base = server
    code, r = post(base, "/robot", {"robot": "blue", "op": "ready"})
    assert code == 400 and "confirm" in r["error"]
    code, r = post(base, "/robot", {"robot": "blue", "op": "ready", "confirm": True})
    assert code == 200 and "fcctl.sh ready stock" in r["cmd"] and r["cmd"].startswith("echo DRY-RUN")
    assert wait(lambda: not state(base)["ops"]["blue"]["running"], 3)
    code, r = post(base, "/robot", {"robot": "blue", "op": "down"})
    assert code == 200 and r["cmd"].endswith("fcctl.sh down")
    code, r = post(base, "/robot", {"robot": "blue", "op": "down", "keep_stack": True})
    assert code == 200 and r["cmd"].endswith("fcctl.sh down --keep-stack")
    code, r = post(base, "/robot", {"robot": "blue", "op": "down", "keep_stack": "yes; reboot"})
    assert code == 200 and r["cmd"].endswith("fcctl.sh down")                 # only a JSON true adds the flag


def test_ready_streams_progress_and_down_never_refused(live_ops, monkeypatch):
    import threading
    app, calls = live_ops
    lines = ['{"phase":"starting","elapsed":1.0}\n', "plain log line\n", '{"phase":"homed","elapsed":40.2}\n',
             '{"phase":"ready","elapsed":71.0,"ok":true}\n']
    down_lines = ['{"phase":"begin","ok":true,"elapsed":0.0,"msg":"down"}\n',
                  '{"phase":"error","ok":false,"elapsed":2.1,"msg":"still standing? lie-down not confirmed (walker active):'
                  ' use R3 or support the robot. Stack left running; down --force is unsafe","exit":1,"done":true}\n']
    gate = threading.Event()

    class FakeProc:
        def __init__(self, cmd, **kw):
            calls.append(cmd)
            self.down = cmd[-1].endswith("down")
            self.stdout = iter(down_lines) if self.down else self._lines()

        def _lines(self):
            for i, x in enumerate(lines):
                if i == 2:
                    gate.wait(2)
                yield x

        def wait(self):
            return 1 if self.down else 0

        def kill(self):
            pass

    monkeypatch.setattr(fcapp.subprocess, "Popen", FakeProc)
    for bad in ("stock; reboot", "nope"):
        assert not app.robot_op({"robot": "blue", "op": "ready", "confirm": True, "profile": bad})["ok"]
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert wait(lambda: app.ops["blue"].get("progress", {}).get("phase") == "starting", 2)
    monkeypatch.setattr(app, "source", "camera")                                 # a real robot card
    assert app.robot_card("blue")["state"] == "BUSY"                          # the card counts the seconds
    assert not app.robot_op({"robot": "blue", "op": "status"})["ok"]           # ready still running
    ready_state = app.ops["blue"]
    assert app.robot_op({"robot": "blue", "op": "down", "force": True})["ok"]  # down always goes, never --force
    down_state = app.ops["blue"]
    assert wait(lambda: not down_state["running"], 2)
    gate.set()
    assert wait(lambda: app.robot_phase.get("blue") == "ready" and not ready_state["running"], 2)
    assert ready_state["rc"] == 0 and ready_state["progress"]["ok"] is True
    assert calls[0][-3:] == ["--", "mts", "bash ~/fc-v1/robot/fcctl.sh ready stock --confirm --no-home"]
    assert calls[1][-3:] == ["--", "mts", "bash ~/fc-v1/robot/fcctl.sh down"]
    assert not any("--force" in " ".join(map(str, c)) for c in calls)
    # a refused down (still standing) is loud on the light and the Play screen banners
    assert down_state["rc"] == 1 and "use R3" in down_state["progress"]["error"]
    ps = app.play_state(time.monotonic())
    assert ps["robots"]["blue"]["health"] == {"level": "bad", "text": "still standing? hold it, then E-STOP"}
    assert any(b.get("kind") == "down" and "hold the robot, then E-STOP" in b["text"] for b in ps["banners"])
    assert wait(lambda: any(c[-1].endswith("fcctl.sh status") for c in calls), 2)   # stack options refreshed after ready


def test_cam_url_config_and_feed_endpoint(server, tmp_path):
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    from fc.media import CamFeed
    app, base = server
    p = tmp_path / "robots.json"
    p.write_text(json.dumps([{"id": "blue", "team": "blue", "tag": 10, "host": "mts", "profile": "stock",
                              "cam_url": "http://10.0.0.5:8090/stream.mjpg"}]))
    robots, _ = load_robot_config(p)
    assert robots[0].cam_url == "http://10.0.0.5:8090/stream.mjpg"
    jpg = b"\xff\xd8" + b"fake-jpeg-body" + b"\xff\xd9"

    class Mjpeg(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):  # noqa: N802
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            try:
                for _ in range(60):
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.05)
            except OSError:
                pass

    cam = ThreadingHTTPServer(("127.0.0.1", 0), Mjpeg)
    cam.daemon_threads = True
    threading.Thread(target=cam.serve_forever, daemon=True).start()
    app.cams["blue"] = CamFeed(f"http://127.0.0.1:{cam.server_address[1]}/stream.mjpg")
    try:
        assert wait(lambda: state(base)["play"]["robots"]["blue"]["cam"]["ok"], 3)
        assert get(base, "/cam/blue.jpg") == (200, jpg)
    finally:
        app.cams["blue"].close()
        cam.shutdown()
    dead = CamFeed("http://127.0.0.1:9/none.mjpg", retry_s=0.1)
    assert wait(lambda: dead.error not in (None, "connecting"), 3) and not dead.status()["ok"]
    dead.close()


# ---- v1.1: e-stop, fast-play limits, stack options (2026-11-23) -------------------------
def test_fast_play_limits_follow_link_ceiling():
    from fc.link import CEIL
    assert fcapp.LIMITS["max_vx"] == (0.0, CEIL["vx"]) == (0.0, 1.5)
    assert fcapp.LIMITS["max_wz"] == (0.0, 2.0)
    ok, err = validate_params({"max_vx": 0.3, "max_wz": 1.0}, {"max_vx": 1.2, "max_wz": 2.5})
    assert ok == {"max_vx": 1.2} and len(err) == 1


def test_estop_latches_holds_zero_and_never_auto_clears(server):
    app, base = server
    sent = []

    class FakeLink:   # the sim app has no link; record the burst the way Link.estop would send it
        def estop(self, ids, burst=5, gap_s=0.02):
            sent.append((list(ids), burst, time.monotonic()))
            return list(ids)

        def stop_all(self):
            pass

        def status(self):
            return {}

        def drain_acks(self):
            return []

    assert post(base, "/action", {"action": "test", "test": "drive", "robot": "blue"})[0] == 200
    app.link = FakeLink()
    try:
        code, r = post(base, "/action", {"action": "estop", "robot": "blue"})
    finally:
        app.link = None
    # the first e-stop packet before the reply, the rest of the SPEC burst (5 in all) right after on a side thread
    assert code == 200 and r["robots"] == ["blue"] and sent[0][:2] == (["blue"], 1)
    assert wait(lambda: len(sent) == 2, 1) and sent[1][:2] == (["blue"], 4) and sent[1][2] - sent[0][2] >= 0.015
    s = state(base)
    assert s["mode"] == "idle" and s["last_summary"]["result"] == "estop"           # the drive test ended
    assert s["estop"]["blue"]["confirmed"] and "Re-arm = Get up" in s["estop"]["blue"]["text"]
    assert s["play"]["robots"]["blue"]["health"] == {"level": "bad", "text": "down: Get up on its card"}
    assert any(b.get("kind") == "estop" for b in s["play"]["banners"])
    code, r = post(base, "/action", {"action": "test", "test": "step", "robot": "blue", "vx": 0.1})
    assert code == 400 and "estopped" in r["error"]                                 # refused while latched
    assert post(base, "/action", {"action": "go"})[0] == 200
    assert wait(lambda: (state(base)["last_summary"] or {}).get("result") == "estopped", 1)   # play ends at once
    time.sleep(0.3)
    assert "blue" in state(base)["estop"]                                           # still latched
    post(base, "/action", {"action": "stop"})
    assert "blue" in state(base)["estop"]                                           # normal stop does not clear
    assert post(base, "/action", {"action": "estop"})[1]["robots"] == ["blue", "red"]   # no robot = everyone
    assert post(base, "/action", {"action": "estop", "robot": "nope"})[1]["robots"] == ["blue", "red"]  # fail safe
    assert post(base, "/action", {"action": "estop_clear", "robot": "blue"})[1]["cleared"] == ["blue"]  # sim re-arm
    assert set(state(base)["estop"]) == {"red"}


def test_estop_from_acks_and_unconfirmed_operator_estop(live_ops):
    app, calls = live_ops
    now = time.monotonic()
    app._health_watch({"blue": {"estopped": True, "ack_age": 0.01, "extra": {"estop_reason": "fallen: tilt 70 deg"}}})
    assert app.estops["blue"]["by"] == "robot" and app.halted("blue") == "estopped"
    v = app.state()["estop"]["blue"]
    assert "by the robot (fallen: tilt 70 deg)" in v["text"]
    app.estops.clear()
    app.estop_cleared["blue"] = now
    app._health_watch({"blue": {"estopped": True, "ack_age": 0.0}})                 # an ack right after Ready: ignored
    assert "blue" not in app.estops
    app.sim, sim = None, app.sim                                                    # pretend real robot, link off
    try:
        app._latch("red", "operator", confirmed=False)
        assert "NOT CONFIRMED" in app.state()["estop"]["red"]["text"] or "link off" in app.state()["estop"]["red"]["text"]
        app.estops["red"]["t"] -= 0.01
        app._health_watch({"red": {"estopped": True, "ack_age": 0.0}})
        assert app.estops["red"]["confirmed"]
    finally:
        app.sim = sim


def test_ready_rearms_estop_only_if_pressed_before(live_ops, monkeypatch):
    import threading
    app, calls = live_ops
    gate = threading.Event()

    class FakeProc:
        def __init__(self, cmd, **kw):
            calls.append(cmd)
            self.stdout = self._lines()

        def _lines(self):
            gate.wait(2)
            yield '{"phase":"ready","elapsed":9.0,"ok":true,"done":true}\n'

        def wait(self):
            return 0

    monkeypatch.setattr(fcapp.subprocess, "Popen", FakeProc)
    app.estop("blue")
    assert app.halted("blue") == "estopped"
    gate.set()
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert wait(lambda: "blue" not in app.estops, 2)                                # Ready re-armed it
    assert wait(lambda: not app.ops["blue"]["running"], 2)
    gate.clear()
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    time.sleep(0.05)
    app.estop("blue")                                                               # pressed during a Ready
    gate.set()
    assert wait(lambda: not app.ops["blue"]["running"], 2)
    time.sleep(0.05)
    assert app.halted("blue") == "estopped"                                         # stays latched


def test_preset_stack_passes_allowlisted_options_to_ready(live_ops, monkeypatch, tmp_path):
    app, calls = live_ops
    seen = []
    monkeypatch.setattr(app, "_run_stream", lambda rid, state, cmd, timeout: seen.append(cmd) or state.update(running=False))
    app.presets_dir.mkdir(parents=True, exist_ok=True)
    (app.presets_dir / "fastbot.json").write_text(json.dumps({"_stack": {"speed_cap": 0.8, "heading_hold": "off"},
                                                              "max_vx": 0.75}))
    r = app.preset({"op": "load", "name": "fastbot"})
    assert r["ok"] and not r["errors"] and app.preset_stack == {"speed_cap": 0.8, "heading_hold": "off"}
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert seen[-1][-1] == "bash ~/fc-v1/robot/fcctl.sh ready stock --confirm --no-home --speed-cap 0.80 --heading-hold off"
    for bad in ({"speed_cap": 1.51}, {"speed_cap": "0.8; reboot"}, {"heading_hold": "maybe"}, {"rm": 1}, "x"):
        stack, err = fcapp.validate_stack(bad)
        assert err and stack == {}, bad
    (app.presets_dir / "badstack.json").write_text(json.dumps({"_stack": {"speed_cap": 9}, "max_vx": 0.2}))
    r = app.preset({"op": "load", "name": "badstack"})
    assert r["errors"] and app.preset_stack == {}
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert seen[-1][-1] == "bash ~/fc-v1/robot/fcctl.sh ready stock --confirm --no-home"     # no options without _stack
    app.preset({"op": "load", "name": "fastbot"})
    assert app.preset({"op": "save", "name": "copy"})["ok"]
    assert json.loads((app.presets_dir / "copy.json").read_text())["_stack"] == {"speed_cap": 0.8, "heading_hold": "off"}


def test_free_kick_adds_the_kick_controller_to_home_and_ready(live_ops, monkeypatch):
    app, calls = live_ops
    seen = []
    monkeypatch.setattr(app, "_run_stream", lambda rid, state, cmd, timeout: seen.append(cmd) or state.update(running=False))
    assert fcapp.validate_stack({"kick": "on"}) == ({"kick": "on"}, [])
    assert fcapp.validate_stack({"kick": "yes"}) == ({}, ["_stack.kick must be one of ['on', 'off']"])
    assert fcapp.stack_args({"heading_hold": "on", "kick": "off"}) == ["--heading-hold", "on", "--kick", "off"]
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert seen[-1][-1].endswith("ready stock --confirm --no-home")                 # free kick off: as before
    app.params["free_kick"] = "toss"
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    # a Ready of a running stack keeps its stack: fcctl refuses a different --kick, so it gets none (review LF-2)
    assert seen[-1][-1].endswith("ready stock --confirm --no-home")
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True, "home": True})["ok"]   # Home via Ready
    assert seen[-1][-1].endswith("ready stock --confirm --kick on")
    assert app.robot_op({"robot": "blue", "op": "start", "confirm": True})["ok"]                  # Home
    assert wait(lambda: any(str(c[-1]).endswith("start stock --confirm --kick on") for c in calls + seen), 2)
    app.preset_stack = {"kick": "off"}                                               # a preset that says so wins
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert seen[-1][-1].endswith("ready stock --confirm --no-home --kick off")
    app.dry_run_ops = True
    app.robot_status["blue"] = {"speed_cap": 1.5, "heading_hold": "on", "kick": "off"}
    info = app.stack_info("blue")
    assert info["kick"] == "off" and any("no kick controller" in w for w in info["warn"])


def test_stack_info_warns_when_max_vx_exceeds_robot_cap(live_ops):
    app, calls = live_ops
    app.dry_run_ops = True
    app.params["max_vx"] = 0.75
    assert "unknown" in app.stack_info("blue")["warn"][0]
    app.robot_status["blue"] = {"speed_cap": 0.49, "heading_hold": "on"}
    info = app.stack_info("blue")
    assert info["speed_cap"] == 0.49 and info["heading_hold"] == "on" and "0.75 > robot speed cap 0.49" in info["warn"][0]
    app.robot_status["blue"] = {"speed_cap": 0.8, "heading_hold": "on"}
    assert app.stack_info("blue")["warn"] == []


def test_back_cap_preset_and_ready_override(live_ops, monkeypatch):
    app, calls = live_ops
    seen = []
    monkeypatch.setattr(app, "_run_stream", lambda rid, state, cmd, timeout: seen.append(cmd) or state.update(running=False))
    app.presets_dir.mkdir(parents=True, exist_ok=True)
    (app.presets_dir / "backer.json").write_text(json.dumps({"_stack": {"speed_cap": 1.5, "back_cap": 0.45}}))
    assert app.preset({"op": "load", "name": "backer"})["ok"] and app.preset_stack == {"speed_cap": 1.5, "back_cap": 0.45}
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
    assert seen[-1][-1].endswith("ready stock --confirm --no-home --speed-cap 1.50 --back-cap 0.45")
    # ctl ready --back-cap: this start only, on top of the preset's _stack (like play: speed cap 1.5)
    (app.presets_dir / "plain.json").write_text(json.dumps({"_stack": {"speed_cap": 1.5}}))
    assert app.preset({"op": "load", "name": "plain"})["ok"]
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True, "back_cap": 0.4})["ok"]
    assert seen[-1][-1].endswith("ready stock --confirm --no-home --speed-cap 1.50 --back-cap 0.40")
    assert app.preset_stack == {"speed_cap": 1.5}                    # the preset is not changed
    for bad in (0.29, 0.61, "0.4; reboot", True):
        r = app.robot_op({"robot": "blue", "op": "ready", "confirm": True, "back_cap": bad})
        assert not r["ok"] and "back_cap" in r["error"], bad
    for bad in ({"back_cap": 0.7}, {"back_cap": "x"}, {"back_cap": None}):
        assert fcapp.validate_stack(bad) == ({}, ["_stack.back_cap must be a number in [0.3, 0.6]"]), bad


def test_brain_back_clamp_follows_robot_back_cap(live_ops):
    from fc.brain import TUNE, shape
    from fc.core import Cmd
    app, calls = live_ops
    app.robot_status.pop("blue", None)
    p = app.params
    assert app._with_back_cap("blue", p) is p                         # unknown (sim, no status): TUNE 0.3 as today
    q = {**p, "max_vx": 1.0, "accel_vx": 100.0}
    back = lambda: shape(Cmd(-1.0, 0, 0), Cmd(), 1.0, app._with_back_cap("blue", q)).vx   # noqa: E731
    assert abs(back() + TUNE["max_vx_back"]) < 1e-9 and TUNE["max_vx_back"] == 0.3
    app.robot_status["blue"] = {"speed_cap": 1.5, "back_cap": 0.3}    # new fcctl, no --back-cap: identical
    assert abs(back() + 0.3) < 1e-9
    app.robot_status["blue"] = {"speed_cap": 1.5, "back_cap": 0.45}   # started with --back-cap 0.45
    assert abs(back() + 0.45) < 1e-9
    for junk in (0.9, "0.45", True, None):                            # out of range / not a number: ignored
        app.robot_status["blue"] = {"back_cap": junk}
        assert abs(back() + 0.3) < 1e-9, junk
    app.dry_run_ops = True
    app.preset_stack = {"back_cap": 0.45}
    app.robot_status["blue"] = {"speed_cap": 1.5, "heading_hold": "on", "back_cap": 0.3}
    info = app.stack_info("blue")
    assert info["back_cap"] == 0.3 and any("back cap 0.45, robot runs 0.3" in w for w in info["warn"])


def test_shipped_stack_presets():
    data = {n: json.loads((fcapp.PRESETS / f"{n}.json").read_text()) for n in ("play", "slow")}
    stack, err = fcapp.validate_stack(data["play"].get("_stack"))
    assert not err and stack == {"speed_cap": 1.5}        # the speed ladder runs live under the walker cap
    assert 0.75 <= data["play"]["max_vx"] <= 1.1 and data["slow"]["max_vx"] <= 0.15
    assert fcapp.validate_stack(data["slow"].get("_stack"))[0] == stack   # same walker cap: slow -> play needs no Ready


# ---- camera goalie: shot counting, ball track, camera paused ---------------------------------
from fc.app import ShotCounter, ball_crossing  # noqa: E402
from fc.core import Ball, Pose, RobotObs, World, load_field  # noqa: E402


def _w(t, ball, keeper=None):
    robots = {"blue": RobotObs("blue", Pose(*keeper, 0.0), t)} if keeper else {}
    return World(t, Ball(*ball, t), robots)


def _shoot(sc, v=1.0, y_end=0.0, keeper=None, stop_at=None, t0=0.0, decel=0.3):
    """Ball rolled from x = 0 at the west (blue) goal: straight at (-L/2, y_end), slowing at decel,
    until 0.1 m past the line. stop_at: x where the keeper stops it dead. Returns (results, t_end)."""
    f, out, t = sc.f, [], t0
    L = f.length / 2
    ux, uy = -L, y_end
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    x, y, sp = 0.0, 0.0, v
    while t < t0 + 8 and x > -L - 0.1:
        if stop_at is not None and x <= stop_at:
            sp = 0.0
        out += sc.update(t, _w(t, (x, y, ux * sp, uy * sp), keeper), "blue")
        x, y = x + ux * sp / 30, y + uy * sp / 30
        sp = max(0.0, sp - decel / 30)
        t += 1 / 30
    for k in range(60):   # ball lies still afterwards
        out += sc.update(t + k / 30, _w(t + k / 30, (x, y, 0.0, 0.0), keeper), "blue")
    return out, t + 2


def test_ball_crossing_matches_rolling_model():
    t, y = ball_crossing(Ball(0.0, 0.0, -1.0, 0.0), -1.0, 0.3)
    assert math.isclose(t, (1 - math.sqrt(1 - 0.6)) / 0.3, rel_tol=1e-6) and y == 0.0
    assert ball_crossing(Ball(0.0, 0.0, -0.5, 0.0), -1.0, 0.3)[0] == math.inf   # stops first (needs 0.42 m)
    assert ball_crossing(Ball(0.0, 0.0, 1.0, 0.0), -1.0, 0.3)[0] == math.inf    # rolling away


def test_shot_counter_classifies_conceded_saved_missed():
    f = load_field(TEST_FIELD)
    p = {"ball_decel": 0.3, "shot_vmin": 0.3, "shot_horizon_s": 4.0, "shot_mouth_margin": 0.1, "shot_end_s": 0.3}
    keeper = (-f.length / 2 + 0.25, 0.0)
    sc = ShotCounter("blue", f, p)
    res, t = _shoot(sc, v=1.2)                                           # nobody there: in
    assert [r["result"] for r in res] == ["conceded"] and res[0]["v"] == 1.2
    res, t = _shoot(sc, v=1.2, keeper=keeper, stop_at=keeper[0] + 0.15, t0=t + 4)   # keeper stops it
    assert [r["result"] for r in res] == ["saved"] and res[0]["near"]
    res, t = _shoot(sc, v=1.2, y_end=f.width / 2, t0=t + 1)            # wide of the mouth: not a shot
    assert res == []
    res, t = _shoot(sc, v=1.2, stop_at=-0.6, t0=t + 1)                  # stops short, keeper nowhere near
    assert [r["result"] for r in res] == ["missed"]
    res, t = _shoot(sc, v=0.2, t0=t + 1)                                 # too slow to be a shot
    assert res == []
    assert sc.counts() == {"conceded": 1, "saved": 1, "missed": 1, "unclear": 0, "shots": 3}
    # a "saved" ball that rolls in late becomes conceded; red keeps the east goal
    L = f.length / 2
    sc3 = ShotCounter("blue", f, p)
    sc3.log.append({"t0": 0, "t1": 1.0, "result": "saved", "v": 1, "y": 0, "near": True})
    res = []
    for k, x in enumerate((-L + 0.3, -L + 0.2, -L + 0.1, -L + 0.0, -L - 0.1, -L - 0.12)):   # 0.2 m/s: below shot_vmin
        res += sc3.update(1.1 + k / 15, _w(1.1 + k / 15, (x, 0.0, -0.2, 0.0)), "blue")
    assert res[0]["late"] and sc3.counts()["conceded"] == 1 and sc3.counts()["saved"] == 0
    assert ShotCounter("blue", f, p).update(0.0, None, "blue") == []
    assert ShotCounter("red", f, p).on_target(Ball(0.0, 0.0, 1.5, 0.0))[0]


def test_shot_counter_goal_needs_a_tracked_crossing():
    """Nov 29 floor, video-checked: a ball resting against a post that creeps over the line in camera jitter,
    and a ball turning up inside the goal after a gap from far out, are not goals; a chip whose fixes jump
    from in front of the mouth to beside the net is (the crossing is interpolated between fixes). Dec 1 match
    tracks: tests/test_goal_tracks.py."""
    f = load_field(TEST_FIELD)
    p = {"ball_decel": 0.3, "shot_vmin": 0.3, "shot_horizon_s": 4.0, "shot_mouth_margin": 0.1, "shot_end_s": 0.3}
    L, gw = f.length / 2, f.goal_width / 2

    def feed(sc, fixes, t0=0.0, dt=1 / 15):
        out = []
        for k, fx in enumerate(fixes):
            t = t0 + k * dt
            out += sc.update(t, _w(t, fx) if fx else World(t, None, {}), "blue")
        return out

    post = [(-L + 0.03, gw - 0.1, 0.0, 0.0)] * 30 + [(-L - 0.01 * k, gw - 0.1, 0.0, 0.0) for k in range(1, 8)]
    sc = ShotCounter("blue", f, p)
    assert feed(sc, post) == [] and sc.counts()["conceded"] == 0
    sc = ShotCounter("blue", f, p)
    gone = [(-L + 0.5, 0.0, 0.0, 0.0)] + [None] * 30 + [(-L - 0.03, -0.3, 0.4, 0.0), (-L + 0.02, -0.3, 0.6, 0.0)]
    assert feed(sc, gone) == [] and sc.counts()["conceded"] == 0
    sc = ShotCounter("blue", f, p)
    chip = [(-L + 0.4, 0.4, -3.0, 2.0), (-L + 0.17, 0.38, -3.0, 2.0), (-L - 0.25, 0.82, -3.0, 2.0), (-L - 0.48, 0.94, 0.0, 0.0)]
    res = feed(sc, chip)
    assert [r["result"] for r in res] == ["conceded"] and sc.counts()["shots"] == 1
    # wide of the post (beyond the camera margin) is not a goal; a ball rolled back out of the net is not a shot
    sc = ShotCounter("blue", f, p)
    wide = [(-L + 0.3 - 0.1 * k, -(gw + 0.2), -1.5, 0.0) for k in range(6)]
    assert feed(sc, wide) == [] and sc.counts()["conceded"] == 0
    assert not ShotCounter("blue", f, p).on_target(Ball(-L - 0.1, 0.0, 0.6, 0.0))[0]


def test_shot_counter_agrees_with_sim_physics():
    """Scripted shots in the sim (keeper stands still): every sim goal is a conceded shot, every
    shot the keeper's body stops is saved or missed, never a phantom."""
    from fc.app import PARAM_FALLBACKS
    from fc.brain import DEFAULTS
    from fc.core import Cmd, load_params
    from fc.core import RobotCfg as RC
    from fc.sim import SIM_DEFAULTS, Sim
    field = load_field(TEST_FIELD)
    params = {**PARAM_FALLBACKS, **DEFAULTS, **SIM_DEFAULTS, **load_params()}
    params["ball_decel"] = params["sim_ball_decel"]
    blue = RC("blue", "blue", 10, "", "stock")
    agree, n = 0, 12
    for seed in range(n):
        sim = Sim(field, [blue], params, seed=seed)
        sim.reset("shot_on_goal")
        sc, t = ShotCounter("blue", field, params), 0.0
        while t < 6.0:
            sim.step({"blue": Cmd()}, 1 / 30)
            t += 1 / 30
            sc.update(t, sim.observe(t), "blue")
        scored = any(e.get("type") == "goal" for e in sim.events)
        c = sc.counts()
        assert c["shots"] == 1, (seed, sc.log)
        agree += (c["conceded"] == 1) == scored
    assert agree == n


def test_camera_goalie_counts_shots_in_summary(server):
    """The camera branch of the goalie test (sim swapped out after the start): shots and goals from
    the ball track, counts in the summary."""
    app, base = server
    with app.lock:
        assert app.action({"action": "test", "test": "goalie", "robot": "blue"})["ok"]
        sim, app.sim = app.sim, None
        try:
            f, t = app.field, app.test
            sc_t0 = time.monotonic()
            x, sp = 0.0, 1.2
            now = sc_t0
            while x > -f.length / 2 - 0.15:   # the whole ball over the line
                app._check_test(_w(now, (x, 0.0, -sp, 0.0)), now)
                x, now = x - sp / 30, now + 1 / 30
            app._check_test(_w(now, (x, 0.0, 0.0, 0.0)), now)
            assert t["conceded"] == 1 and t["shots"] == 1
            app.params["test_timeout_s"] = 1.0
            app._check_test(_w(now + 4, (x, 0.0, 0.0, 0.0)), now + 4)   # still in the goal: no second goal
            assert t["conceded"] == 1
            app._check_test(_w(now + 5, (x, 0.0, 0.0, 0.0)), now + 5)
            s = app.last_summary
            assert s["result"] == "done" and s["conceded"] == 1 and s["shots"] == 1 and s["saved"] == 0
            assert s["shot_log"][0]["result"] == "conceded"
        finally:
            app.sim = sim
    assert any("shot on blue's goal: CONCEDED" in e["msg"] for e in app.events)


def test_ball_track_endpoint(server):
    app, base = server
    assert wait(lambda: len(app.ball_track()) > 5, 3)
    code, body = get(base, "/ball_track")
    j = json.loads(body)
    assert code == 200 and len(j["points"]) > 5 and j["now"] > 0
    last = j["points"][-1][0]
    j2 = json.loads(get(base, f"/ball_track?since={last}")[1])
    assert all(p[0] > last for p in j2["points"])


def test_camera_paused_is_logged_and_bannered(server):
    from types import SimpleNamespace
    app, base = server
    with app.lock:
        app.eye = SimpleNamespace(paused=True)
        try:
            app._watch_eye()
            app._watch_eye()
            banners = app.play_state(time.monotonic())["banners"]
            app.eye.paused = False
            app._watch_eye()
        finally:
            app.eye = None
    msgs = [e["msg"] for e in app.events]
    assert sum("CAMERA PAUSED" in m for m in msgs) == 1 and "camera picture moving again" in msgs
    assert banners[0]["kind"] == "camera" and "CAMERA PAUSED" in banners[0]["text"]


def test_autoplay_op_runs_the_loop_and_stop_writes_cycle_metrics(server):
    app, base = server
    code, r = post(base, "/api/op", {"op": "autoplay.start", "args": {"robot": "blue", "minutes": 0, "reset_vx": 0.2}})
    assert code == 200 and r["ok"], r
    assert app.sim.keep_ball and app.mode == "autoplay" and app.auto is not None
    s = state(base)
    assert s["test"]["name"] == "autoplay" and s["play"]["auto"]["phase"] in ("countdown", "attack")
    assert not s["avail"]["autoplay.start"]["enabled"] and "Space stops" in s["avail"]["autoplay.start"]["reason"]
    assert wait(lambda: (app.auto and app.auto.phase == "attack"), 4)
    assert wait(lambda: app.debug.get("blue", {}).get("role") == "attack", 2)  # the brain attacks
    with app.lock:                               # a goal: the referee event drives the loop into its reset
        app.auto.update(time.monotonic(), app.world, ["blue"])
        assert app.auto.phase == "goal" and app.auto.next_team == "red"
    code, r = post(base, "/api/op", {"op": "stop"})
    assert code == 200 and app.mode == "idle" and app.auto is None and not app.sim.keep_ball
    ls = state(base)["last_summary"]
    assert ls["result"] == "stopped" and ls["goals"] == 1 and ls["cycles"] == 1 and ls["cycle_log"][0]["goal"] == "east"
    code, r = post(base, "/api/op", {"op": "autoplay.start", "args": {"reset": "sideways"}})
    assert code == 400 and r["code"] == "bad_args"
    code, r = post(base, "/action", {"action": "test", "test": "autoplay", "after_roll": "later"})
    assert code == 400 and "after_roll" in r["error"]


def test_pov_feeds_only_for_real_robots():
    assert fcapp.pov_feeds_allowed("camera", None, "phone", True)
    assert not fcapp.pov_feeds_allowed("sim", None, "phone", True)
    assert not fcapp.pov_feeds_allowed("camera", "run/overhead.mp4", "phone", True)   # replay
    assert not fcapp.pov_feeds_allowed("camera", None, "synthetic", True)
    assert not fcapp.pov_feeds_allowed("camera", None, "phone", False)                # --no-link


def test_cam_url_follows_the_resolved_control_address(tmp_path):
    from fc.app import cam_url_for
    assert cam_url_for("http://mts:8090/stream.mjpg", "10.1.2.3") == "http://10.1.2.3:8090/stream.mjpg"
    assert cam_url_for("http://mts/stream.mjpg", "mts.local") == "http://mts.local/stream.mjpg"
    assert cam_url_for("", "10.1.2.3") == "" and cam_url_for("http://mts:8090/s", "") == "http://mts:8090/s"
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets", udp_hosts={"blue": "192.168.8.20"})
    try:
        assert app.cfg["blue"].cam_url == "http://192.168.8.20:8090/stream.mjpg"
    finally:
        app.close()


def test_ready_starts_the_pov_feed(server):
    """robots.json gives blue a cam_url, so a successful Ready also runs fcctl cam start (dry run here);
    pov=false skips it."""
    app, base = server
    assert app.cfg["blue"].cam_url and not app.cams                       # sim: no feed opened
    app.DRY_STEP_S = 0.05
    app._dry_phase["blue"] = "homed"                                       # pretend robot already homed: Ready links it
    code, r = post(base, "/robot", {"robot": "blue", "op": "ready", "confirm": True})
    assert code == 200
    assert wait(lambda: any("POV feed on" in e["msg"] for e in app.events), 5)
    n = sum("POV feed" in e["msg"] for e in app.events)
    assert wait(lambda: not app.ops["blue"]["running"], 3)
    code, r = post(base, "/robot", {"robot": "blue", "op": "ready", "confirm": True, "pov": False})
    assert code == 200 and wait(lambda: not app.ops["blue"]["running"], 3)
    time.sleep(0.3)
    assert sum("POV feed" in e["msg"] for e in app.events) == n
    assert post(base, "/robot", {"robot": "blue", "op": "ready", "confirm": True, "pov": "yes"})[0] == 400


def test_presets_never_stack(server):
    app, base = server
    app.presets_dir.mkdir(parents=True, exist_ok=True)
    (app.presets_dir / "brainy.json").write_text(json.dumps({"_note": "b", "_stack": {"speed_cap": 0.8}, "max_vx": 0.6}))
    (app.presets_dir / "other.json").write_text(json.dumps({"_base": "brainy", "max_wz": 0.5}))   # _base: ignored
    assert post(base, "/preset", {"op": "load", "name": "brainy"})[0] == 200
    code, r = post(base, "/preset", {"op": "load", "name": "other"})
    assert code == 200 and r["stack"] == {} and app.params["max_wz"] == 0.5
    assert app.params["max_vx"] == app.base_params["max_vx"]                    # back to base + its own keys


def test_show_settings_are_plain_params():
    from fc.core import load_params
    p = load_params()       # the show runs with whatever brain preset is loaded (play)
    # celebrate_style none for the show (Dec 3): the scorer's spin is an unguarded turn right next to the goal
    assert p["match_s"] == 90 and p["celebrate_style"] == "none" and p["restart_mode"] == "kickoff"
    assert {"kickoff_x_frac", "countdown_s", "celebrate_s", "celebrate_other"} <= set(p)


def test_warmup_runs_in_sim_and_any_stop_ends_it(server):
    app, base = server
    code, r = post(base, "/api/op", {"op": "show.warmup", "args": {}})
    assert code == 200 and r["ok"]
    assert wait(lambda: state(base)["play"]["warmup"] is not None, 2)
    assert wait(lambda: any(st["step"] != "home" for st in state(base)["play"]["warmup"]["robots"].values()), 20)
    assert wait(lambda: any(c["tag"] == "warmup" and (c["vx"] or c["vy"] or c["wz"]) for c in state(base)["cmds"].values()), 5)
    s = state(base)
    assert s["mode"] == "warmup" and s["play"]["robots"]["blue"]["action"]
    post(base, "/action", {"action": "stop"})                                  # Space: ends at once, zero
    s = state(base)
    assert s["mode"] == "idle" and s["play"]["warmup"] is None and s["last_summary"]["result"] == "stopped"
    assert "recentres" in s["last_summary"]
    assert post(base, "/api/op", {"op": "show.warmup", "args": {}})[1]["ok"]
    post(base, "/action", {"action": "estop", "robot": "red"})                 # one robot e-stopped: ends too
    assert wait(lambda: state(base)["mode"] == "idle", 2)
    assert state(base)["last_summary"]["result"] in ("estop", "estopped")
    assert post(base, "/api/op", {"op": "show.warmup", "args": {}})[1]["code"] == "unavailable"   # halted: refused
    post(base, "/action", {"action": "estop_clear"})


def test_show_match_celebrates_then_walks_to_the_spots(server):
    app, base = server
    post(base, "/params", {"countdown_s": 0.3, "ball_settle_s": 0.3, "celebrate_style": "spin", "celebrate_s": 1.0,
                           "celebrate_other": "walk", "restart_mode": "kickoff", "kickoff_x_frac": 0.25})
    assert post(base, "/action", {"action": "kickoff"})[0] == 200
    assert app.sim.keep_ball
    assert wait(lambda: state(base)["play"]["flow"]["phase"] == "play", 25)
    with app.lock:     # the operator rolls one in: a goal for blue in the east goal
        app.sim.kick(app.field.length / 2 - 0.3, 0.0, 2.0, 0.0)
    assert wait(lambda: state(base)["play"]["flow"]["phase"] == "celebrate", 5)
    s = state(base)
    assert s["play"]["flow"]["scorer"] == "blue" and s["play"]["flow"]["score"]["blue"] == 1
    assert wait(lambda: state(base)["cmds"]["blue"]["tag"] in ("celebrate", "goto"), 3)
    assert wait(lambda: state(base)["play"]["flow"]["phase"] == "kickoff", 8)
    assert wait(lambda: state(base)["play"]["flow"]["phase"] in ("countdown", "play"), 30), state(base)["play"]["flow"]
    post(base, "/action", {"action": "end"})
    assert not app.sim.keep_ball


def test_dry_run_pretend_robot_walks_home_ready_down(server):
    """--dry-run-ops: a pretend robot answers status / ready / getup / down like fcctl, so the Home -> Ready flow
    can be rehearsed in the browser with no robot. down keep_stack leaves it homed (no stand needed)."""
    app, base = server
    app.DRY_STEP_S = 0.05

    def op(name, **args):
        code, r = post(base, "/api/op", {"op": name, "args": {"robot": "blue", **args}})
        assert code == 200 and r["ok"] and r["cmd"].startswith("echo DRY-RUN"), r
        assert wait(lambda: not state(base)["ops"]["blue"]["running"], 5)
        return state(base)

    assert op("robot.status")["play"]["robots"]["blue"]["phase"] == "off"
    code, r = post(base, "/api/op", {"op": "robot.ready", "args": {"robot": "blue", "confirm": True}})
    assert not r["ok"] and "HOME" in r["error"]                     # Ready never homes, pretend or not
    assert op("robot.ready", confirm=True, home=True)["play"]["robots"]["blue"]["phase"] == "homed"
    assert op("robot.ready", confirm=True)["play"]["robots"]["blue"]["phase"] == "ready"
    assert op("robot.down", keep_stack=True)["play"]["robots"]["blue"]["phase"] == "homed"
    assert op("robot.status")["play"]["robots"]["blue"]["phase"] == "homed"
    assert op("robot.down")["play"]["robots"]["blue"]["phase"] == "off"
    s = op("robot.getup", confirm=True)                             # stack off: get up refuses, like fcctl
    assert s["ops"]["blue"]["rc"] == 1 and s["play"]["robots"]["blue"]["phase"] == "off"
    # a Ready that slipped past the status check (stack died since): --no-home, refused, nothing homes
    r = app.robot_op({"robot": "blue", "op": "ready", "confirm": True})
    assert r["ok"] and r["cmd"].endswith("ready stock --confirm --no-home")
    assert wait(lambda: not state(base)["ops"]["blue"]["running"], 5)
    s = state(base)
    assert s["ops"]["blue"]["rc"] == 7 and s["ops"]["blue"]["progress"]["at"] == "not_homed"
    assert s["play"]["robots"]["blue"]["phase"] == "off"


def test_mode_start_runs_each_mode_and_asks_before_replacing(server):
    app, base = server
    run = lambda **a: post(base, "/api/op", {"op": "mode.start", "args": a})[1]  # noqa: E731
    r = run(mode="goalie", robot="blue", seconds=20)
    assert r["ok"] and state(base)["test"]["name"] == "goalie" and state(base)["test"]["show"] == "goalie"
    t = state(base)["test"]
    assert t["seconds"] == 20 and 0 < t["time_left"] <= 20
    r = run(mode="offense", robot="blue", seconds=120)               # busy: refused, says what runs
    assert not r["ok"] and r["code"] == "refused" and "Goalie is running" in r["error"]
    r = run(mode="offense", robot="blue", seconds=120, replace=True)
    t = state(base)["test"]
    assert r["ok"] and r["ended"] == "Goalie" and t["name"] == "autoplay" and t["show"] == "offense"
    assert t["reset"] == "none" and t["after_roll"] == "attack" and t["minutes"] == 2   # the robot never carries the ball back
    assert 100 < t["time_left"] <= 120
    assert app.last_summary["test"] == "goalie" and app.last_summary["result"] == "replaced"
    r = run(mode="pvp", seconds=60, replace=True)
    s = state(base)
    assert r["ok"] and s["play"]["flow"] and s["play"]["playing"] == ["blue", "red"] and s["params"]["match_s"] == 60
    r = run(mode="human", robot="red")
    assert not r["ok"] and "match" in r["error"]                     # a match runs: ask first
    r = run(mode="human", robot="red", seconds=90, replace=True)
    s = state(base)
    assert r["ok"] and s["play"]["playing"] == ["red"] and s["test"]["show"] == "human" and s["params"]["match_s"] == 90
    assert s["play"]["last_match"]["result"] == "ended"                # the replaced match kept its final score
    post(base, "/api/op", {"op": "stop"})
    post(base, "/api/op", {"op": "match.end", "args": {"confirm": True}})
    assert run(mode="pvp", seconds=5)["code"] == "bad_args"            # below the 10 s floor
    assert state(base)["mode"] == "idle"


def test_goalie_seconds_ends_the_run_and_summary_names_the_test(server):
    app, base = server
    assert post(base, "/api/op", {"op": "test.run", "args": {"test": "goalie", "robot": "blue", "seconds": 1}})[1]["ok"]
    assert wait(lambda: state(base)["mode"] == "idle", 4)
    s = state(base)["last_summary"]
    assert s["test"] == "goalie" and s["result"] == "done" and "saved" in s and "conceded" in s


def test_failed_rearm_op_asks_the_robot_instead_of_showing_a_fault(live_ops, monkeypatch):
    """fcctl ready / getup progress words (begin, error...) are not robot phases: a refused Get up (tilt gate) must
    leave the card on Get up, not "FAULT: STOP STACK" (which would force a re-home on the stand)."""
    import fc.app as fcapp
    from fc.play import robot_state
    app, calls = live_ops

    class P:
        def __init__(self, lines, rc):
            self.stdout, self.rc = iter(lines), rc

        def wait(self):
            return self.rc

        def kill(self):
            pass

    status = {"phase": "homed", "estopped": True}
    monkeypatch.setattr(fcapp.subprocess, "run", lambda cmd, **kw: calls.append(cmd) or
                        fcapp.subprocess.CompletedProcess(cmd, 0, json.dumps(status) + "\n", ""))
    app._set_phase("blue", "homed")
    state = {"op": "getup", "out": "", "progress": {}, "t0": time.monotonic()}
    refused = ['{"phase":"begin","ok":true,"msg":"profile stock (get up: no homing)"}\n',
               '{"phase":"error","ok":false,"msg":"robot not upright (tilt 80 deg, limit 25)","at":"upright","exit":6,"done":true}\n']
    app._stream_body("blue", state, P(refused, 6), 5)
    assert state["rc"] == 6 and "not upright" in state["progress"]["error"]
    assert calls[-1][-1].endswith("fcctl.sh status") and app.robot_phase["blue"] == "homed"   # asked, not "error"
    su = robot_state("camera", "pi@blue", False, app.robot_phase["blue"], app.phase_age("blue"), state,
                     {"by": "robot", "reason": "fallen"}, False, rid="blue")
    assert su["state"] == "DOWN" and su["primary"]["op"] == "robot.getup" and "FAULT" not in su["say"]
    # status unreachable after the failure: phase unknown (Check), never a stale or made-up one
    monkeypatch.setattr(fcapp.subprocess, "run", lambda cmd, **kw: fcapp.subprocess.CompletedProcess(cmd, 255, "", "ssh"))
    app._stream_body("blue", {"op": "ready", "out": "", "progress": {}, "t0": time.monotonic()},
                     P(['{"phase":"standing_up","ok":true,"msg":"activating"}\n'], 255), 5)
    assert "blue" not in app.robot_phase
    # a good run still tracks the real phases
    ok = ['{"phase":"begin","ok":true,"msg":"x"}\n', '{"phase":"homed","ok":true,"msg":"x"}\n',
          '{"phase":"standing_up","ok":true,"msg":"x"}\n', '{"phase":"bridge","ok":true,"msg":"x"}\n']
    app._stream_body("blue", {"op": "ready", "out": "", "progress": {}, "t0": time.monotonic()}, P(ok, 0), 5)
    assert app.robot_phase["blue"] == "homed"

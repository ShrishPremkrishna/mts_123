"""The operation registry: manifest shape, validation, availability, and /api/op over HTTP."""
import json
import threading
import time
import urllib.error
import urllib.request

import pytest

from fc import ops
from fc.app import App, serve


@pytest.fixture
def app(tmp_path):
    a = App("sim", dry_run_ops=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    yield a
    a.close()


@pytest.fixture
def server(tmp_path):
    a = App("sim", dry_run_ops=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    a.start()
    srv = serve(a, "127.0.0.1", 0)
    t0 = time.monotonic()
    while (a.world is None or len(a.world.robots) < 2) and time.monotonic() - t0 < 3:
        time.sleep(0.02)
    yield a, f"http://127.0.0.1:{srv.server_address[1]}"
    a.close()
    threading.Thread(target=srv.shutdown, daemon=True).start()   # it waits up to 0.5 s for the serve loop


def http(base, path, body=None):
    req = urllib.request.Request(base + path, json.dumps(body).encode() if body is not None else None,
                                 {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_manifest_is_complete_and_json(app):
    m = ops.manifest(app)
    assert m["version"] == ops.VERSION and json.loads(json.dumps(m)) == m
    names = [o["name"] for o in m["ops"]]
    assert len(names) == len(set(names))
    for o in m["ops"]:
        assert o["label"] and o["doc"] and o["group"] and o["safety"] in ops.SAFETY
        for p in o["params"].values():
            assert p["type"] in ("str", "num", "int", "bool", "robot", "robots", "dict")
    by = {o["name"]: o for o in m["ops"]}
    assert by["stop"]["key"] == "Space" and by["estop"]["key"] == "Esc"
    assert by["match.job"]["params"]["robot"]["choices"] == ["blue", "red"]
    assert by["robot.ready"]["ask"]


def test_keys_are_unique_except_mutually_exclusive_groups(app):
    keys = {}
    for o in ops.REGISTRY.values():
        if o.key:
            keys.setdefault(o.key, []).append(o.name)
    shared = {k: v for k, v in keys.items() if len(v) > 1}
    assert set(shared) == {"P"}, shared            # anything else sharing a key is a bug


def test_one_p_op_enabled_in_every_flow_phase(app):
    p_ops = [o.name for o in ops.REGISTRY.values() if o.key == "P"]

    def enabled():
        with app.lock:
            av = ops.availability(app)
        return [n for n in p_ops if av[n]["enabled"]]

    assert enabled() == []            # no match: P never starts one (Start is a button; was: P after full time began a match)
    assert ops.call(app, "match.kickoff")["ok"]
    for phase, want in (("kickoff", "match.start_now"), ("restart", "match.start_now"), ("countdown", "match.pause"),
                        ("play", "match.pause"), ("goal", "match.pause"), ("celebrate", "match.pause"),
                        ("paused", "match.resume")):
        app.flow.phase = phase
        assert enabled() == [want], phase
    with app.lock:                  # the free kick: P pauses in every stage. KICK swings the leg at once beside the
        # hand that placed the ball, so it is a button with no key (match.kick), never what the pause key does
        app._play_action("end", {})
        app.params["free_kick"] = "blue"
    assert ops.call(app, "match.kickoff")["ok"] and app.flow.phase == "free_kick"
    assert ops.REGISTRY["match.kick"].key is None
    for stage in ("walk", "place", "kick", "result"):
        app.flow.fk["stage"] = stage
        assert enabled() == ["match.pause"], stage
        with app.lock:
            assert ops.availability(app)["match.kick"]["enabled"] == (stage == "place"), stage
    app.flow.fk["stage"] = "walk"
    assert ops.call(app, "match.kick")["code"] == "unavailable" and app.flow.fk["stage"] == "walk"
    app.flow.fk["stage"] = "place"
    assert ops.call(app, "match.start_now")["code"] == "unavailable" and app.flow.fk["stage"] == "place"
    with app.lock:                  # the raw action is refused too (fc.ctl show go, an old page)
        assert not app._play_action("start_now", {})["ok"] and app.flow.fk["stage"] == "place"
    assert ops.call(app, "match.kick")["ok"] and app.flow.fk["stage"] == "kick"   # KICK fires at once
    assert ops.call(app, "match.pause")["ok"] and enabled() == ["match.resume"]


class _KickLink:
    """Robot-source stand-in: acks whose bridge block says whether a kick controller is loaded."""

    def __init__(self, ctl):
        self.ctl = {"blue": ctl, "red": ctl}

    def status(self):
        return {rid: {"connected": True, "bridge": {"kick_ctl": c}, "extra": {}} for rid, c in self.ctl.items()}

    def stop_all(self, burst=3):
        pass

    def close(self):
        pass


def test_free_kick_refused_without_a_kick_controller_on_the_robot_source(app):
    app.params["free_kick"] = "blue"
    app.link = _KickLink(None)
    app._lstat = app.link.status()
    why = "Free kick: Blue's stack has no kick controller. Set the free kick before Home (stack kick on), or set it off"
    for name in ("match.kickoff", "match.play_here"):
        r = ops.call(app, name)
        assert r["code"] == "unavailable" and r["error"] == why, name
    with app.lock:
        assert app._play_action("kickoff", {})["error"] == why and app.flow is None   # the legacy path too
    assert app.start_mode("pvp")["error"] == why and app.flow is None
    app.link.ctl["blue"] = "neural_controller_kick"                          # only the kicker needs it
    app._lstat = app.link.status()
    assert ops.call(app, "match.kickoff", {})["ok"] and app.flow.phase == "free_kick"
    with app.lock:
        app._play_action("end", {})
        app.params["free_kick"] = "toss"                                     # a toss: either robot may kick
    assert ops.call(app, "match.kickoff")["error"].startswith("Free kick: Red's stack")
    app.params["free_kick"] = "off"
    assert ops.call(app, "match.kickoff")["ok"] and app.flow.fk is None and app.flow.phase == "kickoff"
    app.link = None


def test_a_running_match_is_only_replaced_by_restart_which_asks(app):
    """Dec 2 audit: K mid-match read "Restart" and wiped a 2-0 match unasked. Now K and Start refuse while a match
    runs (op and the legacy /action path alike); Restart needs confirm=true and starts over at 0-0."""
    assert ops.call(app, "match.play_here")["ok"]
    app.flow.score["blue"] = 2
    for name in ("match.kickoff", "match.play_here"):
        assert ops.call(app, name)["code"] == "unavailable", name
    with app.lock:
        assert not app._play_action("kickoff", {})["ok"] and app.flow.score["blue"] == 2
        assert not app._play_action("nonsense", {})["ok"] and app.flow is not None    # unknown never ends it
    assert ops.call(app, "match.restart")["code"] == "bad_args"                     # confirm required
    assert ops.REGISTRY["match.restart"].ask
    assert ops.call(app, "match.restart", {"confirm": True})["ok"]
    assert app.flow.score == {"blue": 0, "red": 0} and app.flow.phase == "countdown"


def test_reset_never_leaves_a_pause(app):
    """Dec 2 audit: R while paused sent both robots straight into the kickoff walk, no countdown."""
    assert ops.call(app, "match.play_here")["ok"]
    app.flow._set("play", time.monotonic())
    assert ops.call(app, "match.pause")["ok"]
    r = ops.call(app, "match.reposition")
    assert r["code"] == "unavailable" and "Resume first" in r["error"]
    with app.lock:
        assert not app._play_action("reposition", {})["ok"]
        app._play_action("variant", {"playing": ["blue"]})          # players change while paused: still paused
    assert app.flow.phase == "paused"


def test_validation_and_error_codes(app):
    r = ops.call(app, "nope")
    assert not r["ok"] and r["code"] == "unknown_op"
    r = ops.call(app, "match.job", {"robot": "blue"})
    assert r["code"] == "bad_args" and "missing job" in r["error"]
    r = ops.call(app, "match.job", {"robot": "blue", "job": "fly", "extra": 1})
    assert r["code"] == "bad_args" and "job must be one of" in r["error"] and "unknown argument" in r["error"]
    assert ops.call(app, "match.touch", {"delta": True})["code"] == "bad_args"
    assert ops.call(app, "match.pause")["code"] == "unavailable"            # availability is enforced
    assert ops.call(app, "robot.ready", {"robot": "blue"})["code"] == "bad_args"     # confirm required
    assert ops.call(app, "robot.ready", {"robot": "blue", "confirm": False})["code"] == "bad_args"
    assert ops.call(app, "params.set", {"values": {"max_vx": 9}})["code"] == "refused"


def test_explicit_match_ops_are_deterministic(app):
    assert ops.call(app, "match.kickoff")["ok"]
    app.flow.phase = "play"
    assert ops.call(app, "match.pause")["ok"] and app.flow.phase == "paused"
    assert ops.call(app, "match.pause")["code"] == "unavailable"             # never a toggle
    assert ops.call(app, "match.resume")["ok"] and app.flow.phase == "countdown"
    with app.lock:
        nxt = ops.availability(app)["match.players"]
    assert nxt["label"] == "2 players" and nxt["args"] == {"robots": ["blue"]}
    assert ops.call(app, "match.players", nxt["args"])["playing"] == ["blue"]
    with app.lock:
        assert ops.availability(app)["match.players"]["label"] == "BLUE solo"
    assert ops.call(app, "match.end")["code"] == "bad_args" and app.flow is not None   # E asks first
    assert ops.call(app, "match.end", {"confirm": True})["ok"] and app.flow is None


def test_estop_unknown_robot_stops_everyone_and_says_so(app):
    r = ops.call(app, "estop", {"robot": "zzz"})
    assert r["ok"] and r["robots"] == ["blue", "red"] and "unknown robot" in r["warnings"][0]
    assert set(app.estops) == {"blue", "red"}
    assert ops.call(app, "estop.clear")["ok"] and not app.estops


def test_stop_and_estop_are_never_refused_for_their_arguments(app):
    """A malformed stop/e-stop acts on every robot (like the legacy /action estop) and says so."""
    for args in ({"robot": 5}, {"robots": ["blue"]}, "all", ["blue"], {"robot": "blue", "now": True}):
        app.estops.clear()
        r = ops.call(app, "estop", args)
        assert r["ok"] and r["robots"] == ["blue", "red"] and "every robot" in r["warnings"][-1], args
        assert set(app.estops) == {"blue", "red"}
    for args in ({"robot": "blue"}, {"x": 1}, "now", None):
        r = ops.call(app, "stop", args)
        assert r["ok"], args
    assert "warnings" not in ops.call(app, "stop")
    app.estops.clear()
    assert ops.call(app, "estop", {"robot": "blue"})["robots"] == ["blue"] and set(app.estops) == {"blue"}
    assert ops.call(app, "match.touch", "all")["code"] == "bad_args"             # other ops stay strict


def test_robot_ops_unavailable_in_plain_sim(tmp_path):
    a = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")   # no --dry-run-ops
    try:
        with a.lock:
            av = ops.availability(a)
        robot_ops = [n for n in ops.REGISTRY if n.startswith("robot.")]
        assert robot_ops and all(not av[n]["enabled"] and "sim" in av[n]["reason"] for n in robot_ops)
        r = ops.call(a, "robot.ready", {"robot": "blue", "confirm": True})
        assert r["code"] == "unavailable" and not a.ops                       # nothing ran
    finally:
        a.close()


def test_robot_ready_needs_a_fresh_phase_and_home_to_home(app):
    from fc.play import PHASE_FRESH_S
    go = lambda **kw: ops.call(app, "robot.ready", {"robot": "blue", "confirm": True, **kw})  # noqa: E731
    r = go()
    assert r["code"] == "refused" and "robot.status" in r["error"] and not app.ops   # never checked
    app._set_phase("blue", "off")
    assert "HOME" in go()["error"] and not app.ops                           # off needs home=true (on the stand)
    app._set_phase("blue", "homed")
    assert "not off" in go(home=True)["error"] and not app.ops
    app.robot_phase_t["blue"] -= PHASE_FRESH_S + 1                           # Pi may have rebooted since
    assert "old" in go()["error"] and not app.ops
    app._set_phase("blue", "off")
    r = go(home=True)
    assert r["ok"] and r["cmd"].endswith("fcctl.sh ready stock --confirm") and r["seq"] == app.ops["blue"]["seq"]
    app.ops.clear()
    app._set_phase("blue", "homed")
    r = go()                                                                 # Ready: fcctl never homes (--no-home)
    assert r["ok"] and r["cmd"].endswith("fcctl.sh ready stock --confirm --no-home")


def test_api_ops_and_op_over_http(server):
    app, base = server
    code, m = http(base, "/api/ops")
    assert code == 200 and any(o["name"] == "match.kickoff" for o in m["ops"])
    code, r = http(base, "/api/op", {"op": "match.kickoff", "args": {}})
    assert code == 200 and r["ok"] and r["op"] == "match.kickoff"
    assert http(base, "/api/op", {"op": "match.touch", "args": {"delta": 7}})[0] == 400
    assert http(base, "/api/op", {"op": "nope"})[0] == 404
    code, r = http(base, "/api/op", {"op": "match.resume"})
    assert code == 409 and r["code"] == "unavailable"
    code, r = http(base, "/api/op", {"op": "robot.status", "args": {"robot": "blue"}})
    assert code == 200 and r["cmd"].startswith("echo DRY-RUN")
    for args in ({"robot": 5}, "all", None):                                   # e-stop over HTTP: never a 400
        code, r = http(base, "/api/op", {"op": "estop", "args": args})
        assert code == 200 and r["ok"] and r["robots"] == ["blue", "red"], args


def test_lite_state_and_config(server):
    app, base = server
    code, full = http(base, "/state")
    code, lite = http(base, "/state?lite=1")
    assert full["schema"] == lite["schema"] == App.STATE_SCHEMA
    assert "limits" in full and "limits" not in lite and set(lite["params"]) <= set(App.LITE_PARAMS)
    assert lite["avail"]["stop"]["enabled"] is True
    assert len(json.dumps(lite)) < len(json.dumps(full)) * 0.6
    code, cfg = http(base, "/api/config")
    assert code == 200 and cfg["params"]["max_vx"] == app.params["max_vx"] and cfg["presets"] == [] and "step_s" in cfg["params"]


def test_source_switch_restarts_only_when_idle(app):
    from fc.app import _without_source, restart_argv
    assert _without_source(["--source", "sim", "--port", "1", "--source=camera", "--no-link"]) == ["--port", "1", "--no-link"]
    assert restart_argv("camera", "fast", ["--source", "sim", "--preset", "old", "--port", "1"]) == \
        ["--source", "camera", "--port", "1", "--preset", "fast"]
    assert restart_argv("sim", None, ["--preset=old", "--robots", "blue"]) == ["--source", "sim", "--robots", "blue",
                                                                                 "--preset", "base"]  # base stays base
    go = {"source": "camera", "confirm": True}
    assert ops.call(app, "app.source", go)["code"] == "unavailable"      # no launcher hook
    calls = []
    app.restart_hook = lambda src, preset=None: calls.append((src, preset))
    assert ops.call(app, "app.source", {"source": "camera"})["code"] == "bad_args"            # must be confirmed
    assert ops.call(app, "app.source", {"source": "sim", "confirm": True}) == \
        {"ok": True, "source": "sim", "restarting": False, "op": "app.source"}
    assert ops.call(app, "match.kickoff")["ok"]
    r = ops.call(app, "app.source", go)
    assert r["code"] == "unavailable" and "Stop" in r["error"]                           # never mid-match
    assert ops.call(app, "match.end", {"confirm": True})["ok"]
    app.presets_dir.mkdir(parents=True, exist_ok=True)
    (app.presets_dir / "fast.json").write_text(json.dumps({"max_vx": 0.3}))
    assert ops.call(app, "preset.load", {"name": "fast"})["ok"]
    r = ops.call(app, "app.source", go)
    assert r["restarting"] is True and r["preset"] == "fast"
    t0 = time.monotonic()
    while not calls and time.monotonic() - t0 < 2:
        time.sleep(0.02)
    assert calls == [("camera", "fast")]                                 # the loaded preset survives the restart


def test_show_warmup_toggles_and_refuses_during_a_match(app):
    with app.lock:
        assert ops.availability(app)["show.warmup"] == {"enabled": True, "label": "Warm-up"}
    r = ops.call(app, "show.warmup", {"loops": 1})
    assert r["ok"] and app.mode == "warmup" and app.warm.loops == 1 and r["robots"] == ["blue", "red"]
    with app.lock:
        assert ops.availability(app)["show.warmup"]["label"] == "End warm-up"
    r = ops.call(app, "show.warmup")
    assert r["ok"] and r["finishing"] and app.warm.finishing
    assert ops.call(app, "show.warmup", {"loops": 99})["code"] == "bad_args"
    assert ops.call(app, "match.kickoff")["ok"] and app.warm is None and app.flow is not None   # K replaces it
    r = ops.call(app, "show.warmup")
    assert r["code"] == "unavailable" and "match" in r["error"]


def test_kickoff_never_silently_ends_a_goalie_or_offense_run(app):
    assert ops.call(app, "mode.start", {"mode": "goalie", "robot": "blue", "seconds": 30})["ok"]
    r = ops.call(app, "match.kickoff")
    assert r["code"] == "unavailable" and "Goalie is running" in r["error"] and app.test["name"] == "goalie"
    assert ops.call(app, "match.play_here")["code"] == "unavailable"


def test_robot_getup_needs_confirm_and_runs_fcctl_getup_without_a_fresh_phase(app):
    by = {o["name"]: o for o in ops.manifest(app)["ops"]}
    assert by["robot.getup"]["safety"] == "confirm" and "belly or feet" in by["robot.getup"]["ask"]
    assert ops.call(app, "robot.getup", {"robot": "blue"})["code"] == "bad_args"            # confirm required
    r = ops.call(app, "robot.getup", {"robot": "blue", "confirm": True})   # no phase known: getup never homes
    assert r["ok"] and r["cmd"].endswith("fcctl.sh getup") and app.ops["blue"]["op"] == "getup"


def test_every_op_with_a_question_accepts_the_confirm_the_ui_adds():
    """kit.js asks an op's question, then sends confirm=true: an op that refused it could never run from a button
    (eye.recalibrate did, so Fit field failed with 'unknown argument confirm')."""
    from fc.ops import REGISTRY
    for o in REGISTRY.values():
        if o.ask:
            assert o.extra or ("confirm" in o.params and o.params["confirm"].choices == [True]), o.name


def test_mode_start_refuses_a_real_robot_that_is_not_standing_and_linked(app):
    """Play mode Start with a robot whose card is not READY (phase ready + bridge acks + no latch) would leave it
    standing there: refused server side, and play_state robots[id].not_ready gives the tile its reason. The sim is
    always ready."""
    with app.lock:
        assert app.play_state(0)["robots"]["blue"]["not_ready"] is None             # sim
    app.sim, app.source = None, "camera"                                            # as with real robots
    r = ops.call(app, "mode.start", {"mode": "goalie", "robot": "blue", "seconds": 30})
    assert r["code"] == "refused" and r["error"] == "BLUE not ready (unknown): Check on its card" and app.test is None
    app._set_phase("blue", "ready")
    app.dry_run_ops = False                                                         # no pretend link: needs acks
    assert "not ready (error)" in ops.call(app, "mode.start", {"mode": "goalie", "robot": "blue", "seconds": 30})["error"]
    app.dry_run_ops = True                                                          # pretend robot counts as linked
    assert ops.call(app, "mode.start", {"mode": "goalie", "robot": "blue", "seconds": 30})["ok"]
    r = ops.call(app, "mode.start", {"mode": "pvp", "seconds": 60, "replace": True})
    assert r["code"] == "refused" and "RED not ready" in r["error"] and app.test["name"] == "goalie"   # nothing ended
    with app.lock:
        rs = app.play_state(0)["robots"]
    assert {k: v["not_ready"] for k, v in rs.items()} == {"blue": None, "red": "RED not ready (unknown): Check on its card"}
    assert rs["blue"]["ready"] is True and rs["red"]["ready"] is False                # the pips: the same predicate


def test_kickoff_and_play_need_every_playing_robot_ready(app):
    """K and P start a match only with READY robots (the same not_ready as the tiles): the key shows why."""
    app.sim, app.source = None, "camera"
    for name in ("match.kickoff", "match.play_here"):
        r = ops.call(app, name)
        assert r["code"] == "unavailable" and "BLUE not ready" in r["error"] and app.flow is None, name
        with app.lock:
            assert "RED not ready" in ops.availability(app)[name]["reason"]
            assert "BLUE not ready" in app._play_action(name.split(".")[1], {})["error"]   # server side too
    for rid in ("blue", "red"):
        app._set_phase(rid, "ready")                                                 # dry-run pretend link
    with app.lock:
        assert ops.availability(app)["match.kickoff"]["enabled"]
    app._latch("red", "robot", confirmed=True, reason="fallen")
    assert "red is e-stopped" in ops.call(app, "match.kickoff")["error"]


def test_a_player_down_pauses_the_match_and_p_says_who_is_left_out(app):
    """Bridge latch, legs off or Mark fallen for a playing robot: the match pauses ("BLUE DOWN"), score kept, the
    other robot holds zero; P resumes (labelled "Resume without BLUE" while it is still down)."""
    assert ops.call(app, "match.kickoff")["ok"]
    with app.lock:
        app.flow._set("play", time.monotonic())
        app.flow.score["red"] = 1
    r = ops.call(app, "estop", {"robot": "blue", "fell": True})                      # Mark fallen
    assert r["ok"] and app.flow.phase == "paused" and app.flow.pause_why == "BLUE DOWN"
    assert app.estops["blue"]["reason"].startswith("fell") and app.flow.score["red"] == 1
    with app.lock:
        av = ops.availability(app)
        assert av["match.resume"]["enabled"] and av["match.resume"]["label"] == "Resume without BLUE"
        assert av["match.kickoff"]["reason"]                                         # a restart waits for Get up too
    assert ops.call(app, "estop.clear", {"robot": "blue"})["ok"]                     # sim stand-in for Get up
    with app.lock:
        assert "label" not in ops.availability(app)["match.resume"]
    assert ops.call(app, "match.resume")["ok"] and app.flow.phase == "countdown"
    app._latch("red", "robot", confirmed=True, reason="fallen")                      # a fall the bridge reported
    assert app.flow.phase == "paused" and app.flow.pause_why == "RED DOWN"


def test_resume_names_every_playing_robot_that_is_not_ready(app):
    """P's label and the resume reply come from not_ready (the ONE ready predicate), not only from latches: a playing
    robot whose card went UNKNOWN / HOMED is named too."""
    app.sim, app.source = None, "camera"
    for rid in ("blue", "red"):
        app._set_phase(rid, "ready")                                                 # dry-run pretend link
    assert ops.call(app, "match.kickoff")["ok"]
    with app.lock:
        app.flow._set("play", time.monotonic())
    assert ops.call(app, "match.pause")["ok"]
    with app.lock:
        assert "label" not in ops.availability(app)["match.resume"]
    app._set_phase("blue", None)                                                     # UNKNOWN: no latch
    with app.lock:
        assert ops.availability(app)["match.resume"]["label"] == "Resume without BLUE"
    r = ops.call(app, "match.resume")
    assert r["ok"] and r["without"] == ["blue"]
    assert any(e["msg"].startswith("Resumed without BLUE not ready (unknown)") for e in app.events)


def test_robot_ops_pass_the_operators_yes_to_the_server(app):
    """robot.ready / robot.getup take seen_t (the state t the operator confirmed on): a latch after it refuses them."""
    seen = time.monotonic()
    assert ops.call(app, "estop", {"robot": "blue"})["ok"]
    r = ops.call(app, "robot.getup", {"robot": "blue", "confirm": True, "seen_t": seen})
    assert r["code"] == "refused" and "pressed after you confirmed" in r["error"] and "blue" not in app.ops
    app._set_phase("red", "homed")
    r = ops.call(app, "robot.ready", {"robot": "red", "confirm": True, "seen_t": time.monotonic()})
    assert r["ok"] and app.ops["red"]["t_confirm"] <= app.ops["red"]["t0"]


def test_dry_run_walk_home_ready_mark_fallen_get_up(app, monkeypatch):
    """The owner's flow on the pretend robot: unknown -> Check -> OFF -> Home -> HOMED -> Ready -> READY -> Mark fallen
    -> DOWN (FELL) -> Get up -> READY. Each card state is the server's (the one the UI and the Start check read)."""
    monkeypatch.setattr(App, "DRY_STEP_S", 0.05)
    app.sim, app.source = None, "camera"

    def card():
        with app.lock:
            return app.robot_card("blue")

    def run(op, **kw):
        assert ops.call(app, op, {"robot": "blue", **kw})["ok"]
        t0 = time.monotonic()
        while app.ops["blue"]["running"] and time.monotonic() - t0 < 5:
            time.sleep(0.02)
        return card()

    assert card()["state"] == "UNKNOWN" and card()["primary"]["op"] == "robot.status"
    st = run("robot.status")
    assert st["state"] == "OFF" and st["primary"]["args"] == {"home": True}
    st = run("robot.ready", confirm=True, home=True)
    assert st["state"] == "HOMED" and st["primary"]["label"] == "Ready" and st["primary"]["args"] == {}
    assert run("robot.ready", confirm=True)["state"] == "READY"
    with app.lock:
        assert app.not_ready("blue") is None
    assert ops.call(app, "estop", {"robot": "blue", "fell": True})["ok"]
    st = card()
    assert st["state"] == "DOWN" and st["say"].startswith("BLUE FELL") and st["primary"]["op"] == "robot.getup"
    with app.lock:
        assert app.not_ready("blue") == "BLUE down: Get up on its card"
    st = run("robot.getup", confirm=True)
    assert st["state"] == "READY" and "blue" not in app.estops


# ---- Nov 30 demo setup: battery on demand, why a Home / Ready failed, one question per button ---------------------
def test_battery_op_reads_on_demand_and_lands_in_state(app):
    """robot.battery runs fcctl battery (dry run: a pretend reading) and the card's Battery line reads s.battery."""
    res = ops.call(app, "robot.battery", {"robot": "blue"})
    assert res["ok"] and "fcctl.sh battery" in res["cmd"]
    t0 = time.monotonic()
    while app.ops["blue"]["running"] and time.monotonic() - t0 < 5:
        time.sleep(0.02)
    b = app.state()["battery"]["blue"]
    assert b["ok"] and b["pct"] == 81 and b["volts"] == 16.31 and b["wall_power"] is False and b["error"] is None


def test_low_battery_warns_in_the_ready_question():
    from fc.app import battery_warning, warn_ready
    from fc.play import robot_state
    now = 1000.0
    card = lambda: robot_state("camera", "mts", False, "homed", 1.0, None, None, False, rid="blue")  # noqa: E731
    low = {"ok": True, "pct": 18, "volts": 14.9, "wall_power": False, "error": None, "t": now - 120}
    su = warn_ready(card(), battery_warning(low, now))
    assert su["primary"]["label"] == "Ready" and su["primary"]["ask"].startswith("Battery 18 % (2 min ago): swap it before playing. ")
    assert su["battery_warn"]
    for b in ({**low, "pct": 25}, {**low, "wall_power": True}, {**low, "ok": False}, None):   # fine / wall / no reading
        su = warn_ready(card(), battery_warning(b, now))
        assert su["battery_warn"] is None and not su["primary"]["ask"].startswith("Battery")


def test_battery_failure_says_why(app):
    state = {"op": "battery", "rc": 1, "out": '[fcctl] no battery reading: Error accessing I2C bus\n'
             '{"ok":false,"error":"no battery reading: Error accessing I2C bus"}\n'}
    app._take_battery("blue", state)
    assert not app.battery["blue"]["ok"] and "I2C" in app.battery["blue"]["error"]


def test_battery_is_refused_while_a_mode_runs(app):
    """The battery ADC shares the IMU's I2C bus: Battery is off mid-match / mid-test, with the reason; idle again -> on."""
    assert ops.call(app, "mode.start", {"mode": "goalie", "robot": "blue", "seconds": 30})["ok"]
    with app.lock:
        av = ops.availability(app)["robot.battery"]
    assert not av["enabled"] and "I2C" in av["reason"] and "idle" in av["reason"]
    r = ops.call(app, "robot.battery", {"robot": "blue"})
    assert not r["ok"] and "I2C" in r["error"]
    app.stop()
    with app.lock:
        assert ops.availability(app)["robot.battery"]["enabled"]


def test_failed_ready_names_the_step_and_reason():
    from fc.play import op_failure
    base = {"op": "ready", "running": False, "rc": 1, "home": False}
    assert op_failure({**base, "progress": {"phase": "error", "ok": False, "at": "bridge", "error":
                       "bridge start failed: bridge exited (missing/loose link.key?)"}}) == \
        "Ready: link didn't start: bridge exited (missing/loose link.key?)"
    assert op_failure({**base, "home": True, "progress": {"ok": False, "at": "starting", "error": "start failed: x"}}) \
        == "Home: homing failed: x"
    assert op_failure({**base, "op": "getup", "progress": {"ok": False, "at": "upright", "error": "tilt 76"}}) \
        == "Get up: not upright: tilt 76"
    assert op_failure({**base, "rc": 255, "progress": {}}) == "Ready: not reachable over ssh (power, Wi-Fi)"
    assert op_failure({**base, "rc": 0, "progress": {"ok": True, "phase": "ready"}}) is None
    assert op_failure({**base, "running": True, "rc": None}) is None


# ---- Dec 1: the field size typed in the FIELD CAM card (op field.size), the battery read by itself while idle --------
class _SizeEye:
    """Just enough eye for field.size: a calibrated camera (fitted size) or not, and the eye's field.json copy."""
    paused = False

    def __init__(self, field, size):
        from dataclasses import replace
        self.size, self.field = size, replace(field)
        self._cfg_size = (field.length, field.width)

    def calibrated_size(self):
        return self.size

    def note_cmds(self, now, cmds):
        pass

    def overlay(self):
        return None

    def status(self):
        return {"fps": 30.0, "calibrated": self.size is not None, "message": "ok", "paused": False, "picture_age": 0.0}


@pytest.fixture
def size_app(tmp_path):
    import shutil
    from pathlib import Path
    a = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    a.field_path = tmp_path / "field.json"            # never the site's config
    shutil.copy(Path(__file__).parent / "data" / "field.json", a.field_path)
    data = json.loads(a.field_path.read_text())
    data["goal_edit"] = {"west_dx": 0.02}
    a.field_path.write_text(json.dumps(data))
    a.eye = _SizeEye(a.field, None)
    a.params["eye_fit_measured_field"] = True
    yield a
    a.eye = None
    a.close()


def test_field_size_saves_and_applies_live_without_a_restart(size_app):
    """Uncalibrated camera: the typed size is the field at once (brains share the one Field); field.json keeps every
    other key and the goal edit; the eye's copy (the rectangle the next Fit field uses) follows."""
    app, before = size_app, json.loads(size_app.field_path.read_text())
    r = ops.call(app, "field.size", {"length": 3.3, "width": 2.9})
    assert r["ok"] and r["field_json"] == [3.3, 2.9] and not r["fit_needed"]
    saved = json.loads(app.field_path.read_text())
    assert (saved["length"], saved["width"]) == (3.3, 2.9)
    assert {k: v for k, v in saved.items() if k not in ("length", "width")} == \
        {k: v for k, v in before.items() if k not in ("length", "width")}
    assert app.field_json == (3.3, 2.9) and app.eye._cfg_size == (3.3, 2.9) and app.eye.field.length == 3.3
    assert app.field.width == pytest.approx(2.9) and app.brains["blue"].att_x == pytest.approx(app.field.length / 2)
    s = app.state(lite=True)
    assert s["field_json"] == [3.3, 2.9] and s["params"]["eye_fit_measured_field"] is True


def test_field_size_on_a_calibrated_camera_asks_for_fit_field(size_app):
    """A fitted camera keeps its size (its pixels map to it) until Fit field puts the tags on the new rectangle."""
    app = size_app
    app.eye.size = (3.2, 2.8)
    app._sync_field()
    r = ops.call(app, "field.size", {"length": 3.4, "width": 2.9})
    assert r["ok"] and r["fit_needed"] and r["field_source"] == "camera" and app.field.width == pytest.approx(2.8)
    assert app.state(lite=True)["fit_size"] == [3.2, 2.8]
    app.params["eye_fit_measured_field"] = False   # the fit measures the field itself: the size is only the fallback
    r = ops.call(app, "field.size", {"length": 3.3, "width": 2.9})
    assert r["ok"] and not r["fit_needed"] and "fallback" in r["warnings"][0]


def test_field_size_refusals(size_app, app):
    """Idle only (never under a match / test), camera only, and inside the field limits; nothing is written."""
    before = size_app.field_path.read_text()
    assert ops.call(size_app, "field.size", {"length": 12.0, "width": 2.9})["code"] == "bad_args"
    assert ops.call(size_app, "field.size", {"length": 3.0, "width": 0.5})["code"] == "bad_args"
    assert not size_app.field_size(0.5, 2.0)["ok"]
    size_app.test, size_app.mode = {"name": "goalie", "t0": 0.0}, "goalie"     # a mode runs
    r = ops.call(size_app, "field.size", {"length": 3.3, "width": 2.9})
    size_app.test, size_app.mode = None, "idle"
    assert not r["ok"] and "only while idle" in r["error"]
    assert size_app.field_path.read_text() == before and size_app.field_json != (3.3, 2.9)
    r = ops.call(app, "field.size", {"length": 3.3, "width": 2.9})     # sim: no field camera
    assert not r["ok"] and "camera only" in r["error"]


def test_battery_is_read_by_itself_only_while_idle(tmp_path, monkeypatch):
    """_battery_watch: every BATTERY_POLL_S per robot, only when a manual Battery is allowed (idle) and nothing else
    runs on it (no op, no background status), its phase off or homed (never with the walker up); never under a
    match / test."""
    from fc import app as appmod
    a = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        a.source = "camera"                 # the watch is for real robots (camera source, no dry run)
        calls = []
        monkeypatch.setattr(a, "_refresh_battery", lambda rid: calls.append(rid))

        def watch(now):
            calls.clear()
            a._battery_watch(now)
            t0 = time.monotonic()
            while a._watch_busy and time.monotonic() - t0 < 2:
                time.sleep(0.01)
            return sorted(calls)

        now = time.monotonic()
        assert watch(now) == []                                    # phases unknown: robots maybe off, no ssh
        a.robot_phase.update(blue="ready", red="homed")
        a.ops["red"] = {"op": "ready", "running": True}
        assert watch(now) == []                                    # blue stands (walker on the IMU), red busy
        for ph in ("standing", "busy", "down", "error"):
            a.robot_phase["blue"] = ph
            assert watch(now) == [], ph
        a.robot_phase["blue"] = "off"
        assert watch(now) == ["blue"]                              # stack off: read; red busy with an op
        assert watch(now + 10) == []                               # blue read 10 s ago
        a.ops["red"]["running"] = False
        assert watch(now + 10) == ["red"]
        assert watch(now + 10 + appmod.BATTERY_POLL_S) == ["blue", "red"]
        with a.lock:
            a._begin("play", None)                                 # a match / test runs: never
        assert watch(now + 3 * appmod.BATTERY_POLL_S) == []
        with a.lock:
            a._finish("stopped")
        assert watch(now + 3 * appmod.BATTERY_POLL_S) == ["blue", "red"]
        a.dry_run_ops = True                                       # pretend robots: no background reads
        assert watch(now + 9 * appmod.BATTERY_POLL_S) == []
    finally:
        a.close()


def test_background_battery_failure_keeps_the_last_good_reading(app, monkeypatch):
    import subprocess as sp
    good = {"ok": True, "pct": 64, "volts": 15.6, "wall_power": False, "error": None, "t": 1.0}
    app.battery["blue"] = dict(good)
    app.ssh_probe = lambda *a, **k: True
    monkeypatch.setattr(sp, "run", lambda *a, **k: sp.CompletedProcess(a, 1, '{"ok":false,"error":"I2C busy"}\n', ""))
    app._refresh_battery("blue")
    assert app.battery["blue"] == good
    app.battery.pop("blue")
    app._refresh_battery("blue")
    assert not app.battery["blue"]["ok"] and "I2C busy" in app.battery["blue"]["error"]

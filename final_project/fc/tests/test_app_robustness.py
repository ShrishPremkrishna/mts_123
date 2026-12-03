"""Robustness fixes (Nov 27 audit): halted / link-dead robots out of the Coach and the kickoff wait, field frozen
during a run, ssh keepalives and op cleanup, re-arm pauses a match, default robots / preset, human goals, Link
re-resolve, Space pauses a match."""
import json
import threading
import time
from pathlib import Path

import pytest

import fc.app as fcapp
from fc.app import App, default_robot_ids, restart_argv, start_preset
from fc.core import Ball, Pose, RobotCfg, RobotObs, World, load_field
from fc.play import MatchFlow

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's config/field.json


def wait(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def running(tmp_path):
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    app.start()
    assert wait(lambda: app.world is not None and len(app.world.robots) == 2, 3)
    yield app
    app.close()


@pytest.fixture
def idle(tmp_path):
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    yield app
    app.close()


# ---- 3: the Coach drops halted and link-dead robots -------------------------------------------------
def test_coach_ignores_a_halted_or_link_dead_robot(running):
    app = running
    with app.lock:
        app.mode, app.playing = "play", ["blue", "red"]
        try:
            assert set(app._coach_tasks(app.world)) == {"blue", "red"}
            app._latch("red", "operator", confirmed=True, reason="test")
            assert app.out_of_play("red") == "estopped" and app._coach_tasks(app.world) == {}   # blue plays alone
            app.estops.clear()
            app.link, app._lstat = object(), {"blue": {"connected": True}, "red": {"connected": False}}
            assert app.out_of_play("red") == "no_link" and app.out_of_play("blue") is None
            assert app._coach_tasks(app.world) == {}
        finally:
            app.link, app._lstat, app.mode = None, {}, "idle"


def test_estopped_robot_does_not_make_the_other_shadow_it(running):
    """Sim regression: red e-stopped while near the ball kept blue in defend for 65 s. Now blue plays alone."""
    app = running
    assert app.action({"action": "play_here"})["ok"]            # a match goes on when one robot is e-stopped
    with app.lock:
        app.flow._set("play", time.monotonic())
    assert wait(lambda: app.tasks, 3)
    app.estop("red")
    assert app.flow.phase == "paused" and app.flow.pause_why == "RED DOWN"      # a player down pauses the match
    with app.lock:
        assert app._play_action("resume", {})["ok"]                              # Resume without RED: blue alone
        app.flow._set("play", time.monotonic())
    assert wait(lambda: app.tasks == {} and (app.debug.get("blue") or {}).get("solo") == 1, 3)
    assert app.mode == "match" and app.flow.phase == "play"
    assert app.cmds["red"].vx == 0 and app.cmds["red"].wz == 0
    app.action({"action": "end"})


# ---- 2b: no field resize while something runs ------------------------------------------------------
def test_field_recalibration_waits_for_idle(idle):
    app = idle

    class Eye:
        def calibrated_size(self):
            return (3.20, 2.10)
    app.eye = Eye()
    try:
        L, W = app.field.length, app.field.width
        app.test = {"name": "match"}
        app._sync_field()
        assert (app.field.length, app.field.width) == (L, W)
        assert any("applied when match ends" in e["msg"] for e in app.events)
        app.test = None
        app._sync_field()
        assert (app.field.length, app.field.width) == (3.20, 2.10) and app.field_source == "camera"
    finally:
        app.eye = None


# ---- 5: kickoff does not wait for halted / absent robots; hostless robots not active by default ----
def _world(now, ball=(0.0, 0.0), robots=None):
    return World(now, Ball(ball[0], ball[1], 0.0, 0.0, now),
                 {k: RobotObs(k, Pose(*p), now) for k, p in (robots or {}).items()})


def test_kickoff_counts_out_of_play_robots_as_in_position():
    f = load_field(TEST_FIELD)
    cfg = [RobotCfg("blue", "blue", 10, "", "stock"), RobotCfg("red", "red", 11, "", "stock")]
    p = {"match_s": 300}
    for out, want in (({}, "kickoff"), ({"red": "estopped"}, "countdown")):
        flow, now = MatchFlow(cfg, f, 0.0), 0.0
        for _ in range(60):      # 2 s with the ball still at the centre, blue at its spot, red never there
            now += 1 / 30
            flow.update(now, 1 / 30, _world(now), {"blue": {"done": True}, "red": {}}, [], p, out=out)
        assert flow.phase == want, out
    assert flow.json(now, p)["out"] == {"red": "estopped"}


def test_app_kickoff_excuses_halted_and_long_unseen_robots(idle):
    app = idle
    now = time.monotonic()
    app.flow = MatchFlow([app.cfg["blue"], app.cfg["red"]], app.field, now)
    w = _world(now, robots={"blue": (-1, 0, 0), "red": (1, 0, 3.14)})
    assert app._out_of_kickoff(w, now) == {}
    app._latch("red", "operator", confirmed=True)
    assert app._out_of_kickoff(w, now) == {"red": "estopped"}
    app.estops.clear()
    gone = _world(now, robots={"blue": (-1, 0, 0)})        # the eye dropped red (after 1 s unseen)
    assert app._out_of_kickoff(gone, now + 1.0) == {}       # a short dropout: still waited for
    later = now + fcapp.KICKOFF_ABSENT_S + 0.1
    assert app._out_of_kickoff(_world(later, robots={"blue": (-1, 0, 0)}), later) == {"red": "not seen"}
    app.flow = None


def test_sim_kickoff_proceeds_when_a_robot_is_estopped(running):
    app = running
    assert app.action({"action": "kickoff"})["ok"]
    app.estop("red")
    assert app.flow.phase == "paused" and app.action({"action": "resume"})["ok"]   # Resume without RED
    assert wait(lambda: app.flow is not None and app.flow.phase in ("countdown", "play"), 20)
    assert app.flow.in_pos["red"] is True and app.flow.out == {"red": "estopped"}
    app.action({"action": "end"})


def test_default_robots_skip_hostless_on_camera():
    blue = RobotCfg("blue", "blue", 10, "mts", "stock")
    red = RobotCfg("red", "red", 11, "", "stock")
    assert default_robot_ids("sim", [blue, red], {}) == ["blue", "red"]
    assert default_robot_ids("camera", [blue, red], {}) == ["blue"]
    assert default_robot_ids("camera", [blue, red], {"red": "10.0.0.9"}) == ["blue", "red"]   # udp_host counts
    nohost = RobotCfg("blue", "blue", 10, "", "stock")
    assert default_robot_ids("camera", [nohost, red], {}) == ["blue", "red"]   # none has one: offline rehearsal


# ---- 6: ssh keepalives; a reader error never leaves an op running ----------------------------------
def test_ssh_has_keepalives_and_reader_errors_end_the_op(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(fcapp.subprocess, "run",
                        lambda cmd, **kw: calls.append(cmd) or fcapp.subprocess.CompletedProcess(cmd, 0, "{}\n", ""))

    class BadProc:
        def __init__(self, cmd, **kw):
            calls.append(cmd)
            self.stdout = self._lines()
            self.killed = False

        def _lines(self):
            yield '{"phase":"starting","ok":true}\n'
            raise UnicodeDecodeError("utf-8", b"\xff", 0, 1, "invalid start byte")

        def wait(self):
            return 0

        def kill(self):
            self.killed = True

    monkeypatch.setattr(fcapp.subprocess, "Popen", BadProc)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        assert app.robot_op({"robot": "blue", "op": "status"})["ok"]
        assert wait(lambda: calls and not app.ops["blue"]["running"], 2)
        opts = " ".join(calls[0])
        assert "ServerAliveInterval=5" in opts and "ServerAliveCountMax=3" in opts and "ConnectTimeout=5" in opts
        assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        st = app.ops["blue"]
        assert st["rc"] == -1 and st["progress"]["ok"] is False and "UnicodeDecodeError" in st["progress"]["error"]
        assert app.robot_op({"robot": "blue", "op": "status"})["ok"]          # the next op is not blocked
    finally:
        app.close()


# ---- 7: a re-arm mid-match pauses the match ----------------------------------------------------------
def _fake_rearm_proc(monkeypatch, gate, lines=('{"phase":"ready","elapsed":9.0,"ok":true,"done":true}\n',), rc=0):
    monkeypatch.setattr(fcapp.subprocess, "run",
                        lambda cmd, **kw: fcapp.subprocess.CompletedProcess(cmd, 0, "{}\n", ""))

    class Proc:
        def __init__(self, cmd, **kw):
            self.stdout = self._lines()

        def _lines(self):
            gate.wait(2)
            yield from lines

        def wait(self):
            return rc

        def kill(self):
            pass

    monkeypatch.setattr(fcapp.subprocess, "Popen", Proc)


@pytest.mark.parametrize("op", ["ready", "getup"])
def test_rearm_mid_match_holds_that_robot_briefly_while_the_match_waits(tmp_path, monkeypatch, op):
    """Fall recovery (Dec 3: manual Get up): a player down pauses the match (owner, Dec 1); the re-armed robot holds
    zero for REJOIN_HOLD_S, out of the Coach, then plays from a fresh brain; P resumes."""
    gate = threading.Event()
    _fake_rearm_proc(monkeypatch, gate)
    monkeypatch.setattr(fcapp, "REJOIN_HOLD_S", 0.3)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        with app.lock:
            assert app._play_action("play_here", {})["ok"]
            app.flow._set("play", time.monotonic())
        app.estop("blue")
        assert app.flow.phase == "paused" and app.flow.pause_why == "BLUE DOWN"
        assert app.robot_op({"robot": "blue", "op": op, "confirm": True})["ok"]
        gate.set()
        assert wait(lambda: "blue" not in app.estops, 2)
        with app.lock:
            assert app.flow.phase == "paused" and app.halted("blue") == "rejoining" and app.halted("red") is None
            assert app.out_of_play("blue") == "rejoining"     # the Coach and the kickoff leave it out meanwhile
            cmd, dbg, src = app._decide(app.cfg["blue"], app.world, time.monotonic())
            assert src == "hard" and (cmd.vx, cmd.vy, cmd.wz) == (0, 0, 0) and cmd.tag == "rejoining"
        assert any("rejoins in" in e["msg"] and "P resumes" in e["msg"] for e in app.events)
        assert wait(lambda: app.halted("blue") is None, 2)
        with app.lock:
            assert app.flow.phase == "paused" and app._play_action("resume", {})["ok"] and app.flow.phase == "countdown"
    finally:
        app.close()


def test_rearm_while_idle_has_no_hold(idle):
    app = idle
    with app.lock:
        app.estop("red")
        assert app._estop_clear_sim("red")["cleared"] == ["red"]
        assert app.halted("red") is None                     # nothing drives it at once: no hold to wait out


def test_sim_estop_clear_mid_match_rejoins_after_a_hold(idle):
    app = idle
    with app.lock:
        assert app._play_action("play_here", {})["ok"]
        app.flow._set("play", time.monotonic())
        app.estop("red")
        assert app._estop_clear_sim("red")["cleared"] == ["red"]
        assert app.flow.phase == "paused" and app.halted("red") == "rejoining"    # paused by RED DOWN: P resumes
        app.estop("red")                                      # an e-stop during the hold wins at once
        assert app.halted("red") == "estopped" and "red" not in app.rejoin


def test_estop_pressed_during_getup_is_kept_and_resent_to_the_new_bridge(tmp_path, monkeypatch):
    """A fallen robot is latched by the robot. An operator E-STOP pressed while Get up runs must not be absorbed by that
    old latch (the op's success would clear it): it becomes a fresh operator latch, kept after the op, and resent
    while the op restarts the bridge (and ESTOP_RESEND_S after) so the new bridge trips on it."""
    gate = threading.Event()
    _fake_rearm_proc(monkeypatch, gate)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        with app.lock:
            app._latch("blue", "robot", confirmed=True, reason="fallen")
        assert app.robot_op({"robot": "blue", "op": "getup", "confirm": True})["ok"]
        t0 = app.ops["blue"]["t0"]
        app.estop("blue")
        e = app.estops["blue"]
        assert e["by"] == "operator" and e["t"] >= t0 and "getup" in e["reason"]
        gate.set()
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        assert "blue" in app.estops and app.halted("blue") == "estopped"      # still latched after a "successful" op
        assert any("pressed during Get up" in ev["msg"] for ev in app.events)
        # resend rule (link path): unconfirmed operator press, op running or just ended -> e-stop packets
        now = time.monotonic()
        with app.lock:
            app.estops["blue"].update(confirmed=False, t=now - 60)           # long ago: only the re-arm keeps it
            app.ops["blue"]["t_confirm"] = now - 90                          # (a long Get up: its Yes came before the press)
            assert app._estop_pending(now) == {"blue"}
            app.ops["blue"]["t_end"] = now - fcapp.ESTOP_RESEND_S - 1
            assert app._estop_pending(now) == set()
            app.ops["blue"]["running"] = True
            assert app._estop_pending(now) == {"blue"}
    finally:
        app.close()


def test_old_unconfirmed_estop_is_not_resent_to_the_bridge_of_a_later_get_up(tmp_path, monkeypatch):
    """Dec 3 audit: an operator E-STOP no ack ever confirmed (its bridge was gone) was resent for as long as a later
    Get up ran, however old: the freshly started bridge latched on it and the robot dropped at the end of the Get up.
    That press is what the Get up re-arms (it clears the latch): only a press made after the Yes is resent."""
    gate = threading.Event()
    _fake_rearm_proc(monkeypatch, gate)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        t_old = time.monotonic() - 60
        with app.lock:
            app._latch("blue", "operator", confirmed=False, t=t_old)
            assert app._estop_pending(t_old + 1.0) == {"blue"} and app._estop_pending(time.monotonic()) == set()
        assert app.robot_op({"robot": "blue", "op": "getup", "confirm": True})["ok"]
        with app.lock:
            assert app.ops["blue"]["running"] and app._rearming("blue", time.monotonic())
            assert app._estop_pending(time.monotonic()) == set()             # was {"blue"}: the drop at the end
        gate.set()
        assert wait(lambda: "blue" not in app.estops, 2)                     # and the Get up re-arms it
        app.estop("blue")                                                    # a press after it: the usual resend
        with app.lock:
            app.estops["blue"]["confirmed"] = False
            assert app._estop_pending(time.monotonic()) == {"blue"}
    finally:
        app.close()


def test_getup_failure_keeps_the_latch(tmp_path, monkeypatch):
    gate = threading.Event()
    gate.set()
    _fake_rearm_proc(monkeypatch, gate, lines=(
        '{"phase":"begin","ok":true,"elapsed":0.1,"msg":"profile stock (get up: no homing)","getup":true}\n',
        '{"phase":"error","ok":false,"elapsed":3.2,"msg":"robot not upright (tilt 76.0 deg, limit 25): set it on its '
        'belly or feet, then Get up","at":"upright","upright":false,"tilt_deg":76.0,"exit":6,"done":true}\n'), rc=6)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        with app.lock:
            app._latch("blue", "robot", confirmed=True, reason="fallen")
        assert app.robot_op({"robot": "blue", "op": "getup", "confirm": True})["ok"]
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        op = app.ops["blue"]
        assert op["rc"] == 6 and "belly" in op["progress"]["error"] and "blue" in app.estops
        assert app.robot_op({"robot": "blue", "op": "getup"})["error"] == "getup stands the robot up: send confirm=true"
    finally:
        app.close()


def test_motion_op_refused_for_a_latch_set_after_the_operator_confirmed(tmp_path, monkeypatch):
    """The operator's intent time is the Yes, not the op start: the UI waits 1-70 s for a fresh fcctl status after Yes.
    An E-STOP (or R3 / the robot's own latch) that lands in that wait refuses every motion op (Home, Ready, Re-arm,
    Get up): nothing moves, and the latch stays. A latch from before the Yes is what the operator re-arms: allowed."""
    gate = threading.Event()
    _fake_rearm_proc(monkeypatch, gate)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        seen = time.monotonic()                                         # the screen the operator said Yes on
        app.estop("blue")                                               # then Esc, while the status ran
        for body in ({"op": "ready", "home": True}, {"op": "ready"}, {"op": "getup"}, {"op": "start"}):
            r = app.robot_op({"robot": "blue", "confirm": True, "seen_t": seen, **body})
            assert not r["ok"] and "pressed after you confirmed" in r["error"] and "nothing moved" in r["error"], body
        assert "blue" not in app.ops and app.estops["blue"]["by"] == "operator"
        for bad in ("1", True, float("nan")):
            assert "seen_t" in app.robot_op({"robot": "blue", "op": "getup", "confirm": True, "seen_t": bad})["error"]
        assert app.robot_op({"robot": "blue", "op": "status", "seen_t": seen})["ok"]   # reading never refused
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        r = app.robot_op({"robot": "blue", "op": "getup", "confirm": True, "seen_t": time.monotonic()})
        assert r["ok"]                                                  # Yes after the press: re-arming it is the point
        gate.set()
        assert wait(lambda: not app.ops["blue"]["running"], 2) and "blue" not in app.estops
    finally:
        app.close()


def test_success_clears_only_a_latch_from_before_the_yes(tmp_path, monkeypatch):
    """The latch-clear rule compares against the confirm point (seen_t), not the op start t0: a latch set between the
    Yes and t0 survives the op's success. A future seen_t is clamped to the request time (never widens the rule)."""
    gate = threading.Event()
    _fake_rearm_proc(monkeypatch, gate)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        with app.lock:
            app._latch("blue", "robot", confirmed=True, reason="fallen")
        seen = time.monotonic()
        time.sleep(0.01)
        assert app.robot_op({"robot": "blue", "op": "getup", "confirm": True, "seen_t": seen})["ok"]
        st = app.ops["blue"]
        assert st["t_confirm"] == seen < st["t0"]
        with app.lock:                                                  # a latch that landed after the Yes, before t0
            app.estops["blue"].update(by="operator", t=(seen + st["t0"]) / 2)
        gate.set()
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        assert "blue" in app.estops and app.halted("blue") == "estopped"
        gate.clear()
        with app.lock:
            app.estops.pop("blue")
        assert app.robot_op({"robot": "red", "op": "getup", "confirm": True, "seen_t": time.monotonic() + 999})["ok"]
        assert app.ops["red"]["t_confirm"] <= app.ops["red"]["t0"]
        gate.set()
    finally:
        app.close()


# ---- 9: default preset ---------------------------------------------------------------------------------
def test_start_preset_defaults_to_play():
    assert start_preset(None, ["play", "slow"]) == "play"
    assert start_preset(None, ["slow"]) is None                  # no play.json: base
    assert start_preset("base", ["play"]) is None and start_preset("slow", ["play", "slow"]) == "slow"
    assert restart_argv("sim", None, ["--port", "1"]) == ["--source", "sim", "--port", "1", "--preset", "base"]
    assert (fcapp.PRESETS / "play.json").exists()


# ---- 10: a human's goal is a plain goal pause -------------------------------------------------------
def test_goal_by_a_team_without_a_playing_robot_does_not_celebrate():
    f = load_field(TEST_FIELD)
    p = {"match_s": 300, "celebrate_style": "spin"}
    for scorer, want in (("red", "goal"), ("blue", "celebrate")):
        flow = MatchFlow([RobotCfg("blue", "blue", 10, "", "stock")], f, 0.0, kickoff=False)
        flow._set("play", 0.0)
        flow.update(0.1, 1 / 30, _world(0.1), {}, [scorer], p)
        assert flow.phase == want and flow.score[scorer] == 1, scorer


# ---- 11: robot 2 prep ------------------------------------------------------------------------------------
def test_robot_colors_red_placeholder_is_valid_and_ignored():
    path = fcapp.CONFIG / "robot_colors.json"
    data = json.loads(path.read_text())
    assert "red" in data and data["red"]["colors"] == []
    from fc.eye import load_robot_colors
    cols = load_robot_colors(path)
    assert "red" not in cols and "blue" in cols                  # no colour yet: no blob tracking for red


def test_link_re_resolves_after_a_failure(tmp_path):
    from fc.link import Link
    from fc.robot.keygen import write_key
    key = write_key(tmp_path / "link.key")
    answers = [None, "127.0.0.1"]
    asked = []

    def resolve(host):
        asked.append(host)
        return answers.pop(0) if answers else "127.0.0.1"
    link = Link([RobotCfg("blue", "blue", 10, "mts", "stock")], {}, resolve=resolve, key_file=key)
    try:
        assert wait(lambda: link.status()["blue"]["error"] == "cannot resolve mts", 2)
        link._resolve_t["blue"] -= 10                           # past the retry throttle
        link.send({"blue": fcapp.Cmd.stop()})                   # no address: schedules a re-resolve
        assert wait(lambda: link.status()["blue"]["addr"] == "127.0.0.1", 2)
        assert link.status()["blue"]["error"] is None and link._by_addr["127.0.0.1"] == {"blue"}
        n = len(asked)
        link._st["blue"]["addr"] = None
        link.send({"blue": fcapp.Cmd.stop()})                   # within RESOLVE_RETRY_S: throttled
        time.sleep(0.1)
        assert len(asked) == n
    finally:
        link.close()


# ---- nit: Space pauses a match (zero speed for everyone), the score stays ---------------------------
def test_space_pauses_a_match_and_keeps_the_score(running):
    app = running
    assert app.action({"action": "play_here"})["ok"]
    with app.lock:
        app.flow._set("play", time.monotonic())
        app.flow.score = {"blue": 2, "red": 1}
    r = app.action({"action": "stop"})
    assert r == {"ok": True, "paused": True} and app.mode == "match" and app.flow.phase == "paused"
    time.sleep(0.15)                                            # a few ticks: every robot holds zero
    assert all(c.vx == 0 and c.vy == 0 and c.wz == 0 for c in app.cmds.values())
    assert app.score == {"blue": 2, "red": 1}
    assert app.action({"action": "stop"})["paused"] and app.flow.phase == "paused"   # again: still paused
    assert "End match" in app.busy_reason()
    assert app.action({"action": "end"})["ok"] and app.mode == "idle"
    assert app.last_match["score"] == {"blue": 2, "red": 1}
    assert app.action({"action": "go"})["ok"] and app.action({"action": "stop"}) == {"ok": True}   # non-match: ends
    assert app.mode == "idle"


def test_estop_all_pauses_a_match_and_keeps_the_score(running):
    """Operator, Nov 28: E-STOP all during a match keeps the score like Space. One robot's E-STOP pauses it too (Dec 1)."""
    app = running
    assert app.action({"action": "play_here"})["ok"]
    with app.lock:
        app.flow._set("play", time.monotonic())
        app.flow.score = {"blue": 1, "red": 2}
        app.estop("red")                                        # one robot down: the match pauses, score kept
        assert app.mode == "match" and app.flow.phase == "paused" and app.halted("red") == "estopped"
        assert app.flow.pause_why == "RED DOWN"
        app._estop_clear_sim("red")
        r = app.estop("all")
        assert r["ok"] and sorted(r["robots"]) == sorted(x.id for x in app.active)
        assert app.mode == "match" and app.flow.phase == "paused" and app.flow.pause_why.startswith("E-STOP")
        assert all(app.halted(x.id) == "estopped" for x in app.active)   # latched until Get up / Ready
    time.sleep(0.15)
    assert all(c.vx == 0 and c.vy == 0 and c.wz == 0 for c in app.cmds.values())
    assert app.score == {"blue": 1, "red": 2}
    with app.lock:
        app.estop("all")                                        # again: still paused, still one match
        assert app.flow.phase == "paused" and app.mode == "match"
    assert app.action({"action": "end"})["ok"] and app.mode == "idle"
    assert app.last_match["score"] == {"blue": 1, "red": 2}



# ---- floor, Nov 30: a paused match ends by itself after pause_end_s (summary written, video finalized) ----------
def test_paused_match_auto_ends_and_finalizes_summary_and_video(running):
    import cv2
    import numpy as np
    from pathlib import Path
    from fc.app import validate_params
    from fc.media import Recorder
    app = running
    assert validate_params(app.params, {"pause_end_s": 5})[1] and validate_params(app.params, {"pause_end_s": 4000})[1]
    assert validate_params(app.params, {"pause_end_s": 60})[0] == {"pause_end_s": 60}
    assert app.action({"action": "play_here"})["ok"]
    run_dir = Path(app.test["run_dir"])
    frame = np.zeros((120, 160, 3), np.uint8)
    rec = app.recorder = Recorder(run_dir / "overhead.mp4", lambda: (frame, 0), fps=10)   # sim has no camera
    with app.lock:
        app.flow._set("play", time.monotonic())
        app.flow.score = {"blue": 1, "red": 0}
        app.params["pause_end_s"] = 1.0                          # under the live-edit floor: test only
        app.estop("all")
        assert app.flow.phase == "paused" and app.flow.pause_why == "E-STOP: BLUE, RED"
        assert app.play_state(time.monotonic())["flow"]["pause_why"] == "E-STOP: BLUE, RED"
        # every command sent from here on (sim.step runs under the lock: nothing computed before the e-stop lands
        # after it). Checks what the app SENDS, not the sim pose: a loaded machine's sim robot coasts a few cm.
        sent, step = [], app.sim.step
        app.sim.step = lambda out, dt: (sent.append(dict(out)), step(out, dt))[1]
    assert wait(lambda: app.mode == "idle", 3)                   # ended by itself
    assert wait(lambda: len(sent) >= 3, 3)
    assert all(c.vx == 0 and c.vy == 0 and c.wz == 0 for c in app.cmds.values())
    assert all(c.vx == 0 and c.vy == 0 and c.wz == 0 for out in sent for c in out.values())   # nothing moved them
    assert app.last_match["result"] == "ended" and app.last_match["ended_why"] == "ended after 1 s pause"
    assert app.last_match["score"] == {"blue": 1, "red": 0}
    assert wait(lambda: (run_dir / "summary.json").exists(), 3)
    summ = json.loads((run_dir / "summary.json").read_text())
    assert summ["result"] == "ended" and summ["ended_why"] == "ended after 1 s pause"
    assert summ["pause_why"] == "E-STOP: BLUE, RED" and summ["score"] == {"blue": 1, "red": 0}
    assert summ["video"]["file"] == "overhead.mp4" and summ["video"]["frames"] > 0 and not summ["video"]["error"]
    rec.thread.join(3)
    cap = cv2.VideoCapture(str(run_dir / "overhead.mp4"))      # finalized: the file opens and plays
    assert cap.isOpened() and cap.read()[0] and cap.get(cv2.CAP_PROP_FRAME_COUNT) > 0
    cap.release()


def test_a_running_get_up_holds_the_pause_auto_end(running):
    app = running
    assert app.action({"action": "play_here"})["ok"]
    with app.lock:
        app.params["pause_end_s"] = 0.5
        app.flow.pause(time.monotonic(), "STOP (Space)")
        app.ops["blue"] = {"op": "getup", "running": True}
    time.sleep(1.0)
    assert app.mode == "match" and app.flow.pause_held          # held while the Get up runs
    with app.lock:
        app.ops["blue"]["running"] = False
    assert wait(lambda: app.mode == "idle", 3) and app.last_match["ended_why"] == "ended after 0.5 s pause"

# ---- eye calibration (self-healing eye, 0571987): recalibrate op, honest suspect state, run log ----------
class FakeEye:
    """The eye's calibration surface only: recalibrate / cal_status / calibrated_size / status."""
    paused = False

    def __init__(self, state="ok", why="", size=(3.20, 2.10), ok=True):
        self.cal = {"state": state, "why": why}
        self.size, self.ok, self.asked = size, ok, []

    def cal_status(self):
        return dict(self.cal)

    def calibrated_size(self):
        return self.size

    def recalibrate(self, timeout=8.0, wait=True):
        self.asked.append(timeout)
        if not self.ok:
            return {"ok": False, "message": "fit err 4.1 px > 3 px: calibration kept", "cal": self.cal_status()}
        self.cal = {"state": "ok", "why": "calibrated (operator)"}
        return {"ok": True, "message": "calibrated (operator): field 3.20 x 2.10 m", "cal": self.cal_status()}

    def note_cmds(self, now, cmds):
        pass

    def status(self):
        return {"fps": 30.0, "calibrated": True, "message": "ok", "paused": False, "picture_age": 0.0,
                "cal": self.cal_status()}


def test_eye_recalibrate_op_idle_only(idle):
    from fc import ops
    app = idle
    assert "eye.recalibrate" in {o["name"] for o in ops.manifest(app)["ops"]}
    assert ops.call(app, "eye.recalibrate")["code"] == "unavailable"            # sim: no camera
    app.eye = FakeEye()
    try:
        app.mode = "match"
        r = ops.call(app, "eye.recalibrate")
        assert r["code"] == "unavailable" and "idle" in r["error"] and not app.eye.asked
        app.mode = "idle"
        r = ops.call(app, "eye.recalibrate")
        assert r["ok"] and app.eye.asked == [8.0] and r["field"] == [3.2, 2.1] and r["field_source"] == "camera"
        assert (app.field.length, app.field.width) == (3.20, 2.10)
        assert any("calibrated (operator)" in e["msg"] for e in app.events)
        app.eye.ok = False
        r = ops.call(app, "eye.recalibrate")
        assert not r["ok"] and r["code"] == "refused" and "calibration kept" in r["error"]
    finally:
        app.eye = None


def test_suspect_calibration_banner_and_health_text(idle):
    app = idle
    app.eye = FakeEye("suspect", "3 tags shifted (px 9, 11, 12); last pose kept")
    try:
        ps = app.play_state(time.monotonic())
        b = [x for x in ps["banners"] if x["kind"] == "calibration"]
        assert len(b) == 1 and "UNVERIFIED" in b[0]["text"] and "3 tags shifted" in b[0]["text"]
        assert b[0]["text"].count("pose kept") == 1          # the eye's "; last pose kept" is not said twice
        assert ps["robots"]["blue"]["health"]["text"].endswith("cal unverified (suspect)")
        app.eye.cal = {"state": "unverified", "why": "loaded eye_cal.json"}
        ps = app.play_state(time.monotonic())
        assert not [x for x in ps["banners"] if x["kind"] == "calibration"]
        assert ps["robots"]["blue"]["health"]["text"].endswith("· cal unverified")
        app.eye.cal = {"state": "ok", "why": ""}
        ps = app.play_state(time.monotonic())
        assert "cal" not in ps["robots"]["blue"]["health"]["text"]
    finally:
        app.eye = None


def test_eye_log_record_carries_cal_state(running):
    app = running
    app.eye = FakeEye("suspect", "camera moved")
    app.params["record"] = False                             # no overhead video from a fake eye
    try:
        assert app.action({"action": "go"})["ok"]
        run_dir = app.test["run_dir"]
        time.sleep(1.2)                                      # > one 2 Hz health record
        app.stop()
        from pathlib import Path
        assert wait(lambda: (Path(run_dir) / "summary.json").exists(), 3)
        recs = [json.loads(x) for x in (Path(run_dir) / "events.jsonl").read_text().splitlines()]
        eyes = [r["eye"] for r in recs if "eye" in r]
        assert eyes and all(e["cal"] == "suspect" for e in eyes)
    finally:
        app.eye = None


def test_ack_tilt_held_high_zeroes_translation_then_releases(tmp_path):
    """Run 20261128T065952Z: the laptop kept ramping vx for 0.7 s after the ack read 39 deg. Tick integration: a held
    high ack tilt zeroes vx/vy (wz kept, brain ramp restarts from zero), and commands pass again once upright."""
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    tilt = {"v": 40.0}
    app.link_status = lambda: {"blue": {"imu": {"tilt_deg": tilt["v"], "level": "warn"}, "ack_age": 0.02, "connected": True}}
    try:
        with app.lock:
            assert app._start_test({"test": "drive", "robot": "blue"})["ok"]

        def run(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                app.teleop["blue"] = (1.0, 0.0, 0.5, time.monotonic())
                app.tick(1 / 30)
                time.sleep(1 / 60)
            return app.cmds["blue"]

        c = run(0.8)
        assert (c.vx, c.vy, c.tag) == (0.0, 0.0, "tilt") and c.wz > 0, c
        assert any("TILT on blue" in e["msg"] for e in app.events)
        tilt["v"] = 4.0
        c = run(0.8)
        assert c.vx > 0 and c.tag == "teleop", c
        assert any("tilt on blue back to 4 deg" in e["msg"] for e in app.events)
    finally:
        app.close()


def test_kickoff_refusal_names_the_halt_and_the_way_out(idle):
    """Rehearsal Nov 28: K with red e-stopped said "red halted by the bridge" (also for an operator e-stop) and not
    what to do. The reason now names the halt and the two ways out; the same text on K, P and W."""
    from fc import ops
    app = idle
    with app.lock:
        app.estop("red")
        why = ops.call(app, "match.kickoff")["error"]
        assert why == "red is e-stopped (Get up / Ready re-arms it), or play without it (Who plays)"
        assert ops.availability(app)["show.warmup"]["reason"] == why
        assert app._play_action("play_here", {})["error"] == why
        app.estop("blue")
        assert ops.availability(app)["match.kickoff"]["reason"].endswith("or play without them (Who plays)")
        app.estops.clear()
        app.imu_bad = {"red"}
        assert ops.availability(app)["match.kickoff"]["reason"].startswith("red has a bad IMU")
        app.imu_bad = set()
        assert ops.call(app, "match.kickoff")["ok"]
        app.action({"action": "end"})


class _AckLink:
    """Link stand-in for a sim App: only its status matters (sim never sends). connected toggles the link."""

    def __init__(self):
        self.up, self.gap = True, False   # gap: acks late past the bridge ttl, but still "connected"

    def status(self):
        return {rid: {"connected": self.up, "ack_age": 0.02 if self.up and not self.gap else 0.5 if self.up else 3.0,
                      "zeroed": self.gap or not self.up, "imu": {"level": "ok"}, "mux_ok": True}
                for rid in ("blue", "red")}

    def drain_acks(self):
        return []

    def stop_all(self, burst=3):
        pass

    def close(self):
        pass


def test_link_drop_is_a_hard_stop_and_motion_restarts_from_zero(tmp_path):
    """Rehearsal Nov 28: the brain kept ramping while red had no link, so the first packet after the link came back
    jumped from standstill to 0.45 m/s + 1.17 rad/s. Now: zero while there is no link, zero LINK_BACK_HOLD_S after
    the return, then the normal ramp from zero."""
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    link = app.link = _AckLink()
    app.link_status = link.status
    try:
        with app.lock:
            assert app._start_test({"test": "push_ball", "robot": "blue"})["ok"]

        def run(seconds):
            out, end = [], time.monotonic() + seconds
            while time.monotonic() < end and app.mode == "push_ball":
                app.tick(1 / 30)
                out.append(app.cmds["blue"])
                time.sleep(1 / 60)
            return out

        moving = run(2.0)
        assert max(abs(c.vx) for c in moving) > 0.2, moving[-5:]       # the brain really drives it
        link.up = False
        lost = run(1.0)
        assert lost and all((c.vx, c.vy, c.wz) == (0, 0, 0) for c in lost), lost[-3:]
        assert any("NO LINK to blue" in e["msg"] for e in app.events)
        link.up = True
        back = run(1.2)
        held = [c for c in back if c.tag == "link_back"]
        assert held and all((c.vx, c.vy, c.wz) == (0, 0, 0) for c in held)
        after = back[len(held):]
        assert after and back[0].tag == "link_back"
        first = after[:3]   # ramp from zero: accel_vx 0.6 (keeper 1.5) and accel_wz 2.0 per s, ~30 Hz ticks
        assert all(abs(c.vx) <= 0.16 and abs(c.wz) <= 0.25 for c in first), first
        # healthy link: no gate at all
        assert app._link_gate("blue", time.monotonic()) is None and app._link_gate("red", time.monotonic()) is None
    finally:
        app.close()


# ---- Nov 30: overhead.mp4 unplayable after an app restart mid-run ------------------------------------------------
def test_close_mid_run_finishes_summary_and_video(running):
    """App.close() (Ctrl-C, SIGTERM via main(), the mode-switch restart) ends a running match: summary.json is
    written and the video is finished and plays."""
    import cv2
    import numpy as np
    from pathlib import Path
    from fc.media import Recorder
    app = running
    assert app.action({"action": "play_here"})["ok"]
    run_dir = Path(app.test["run_dir"])
    frame = np.zeros((120, 160, 3), np.uint8)
    rec = app.recorder = Recorder(run_dir / "overhead.mp4", lambda: (frame, 0), fps=10)
    assert wait(lambda: rec.frames >= 5, 3)
    app.close()
    assert not rec.thread.is_alive()
    summ = json.loads((run_dir / "summary.json").read_text())
    assert summ["result"] == "aborted" and summ["ended_why"] == "app closed" and summ["video"]["frames"] >= 5
    cap = cv2.VideoCapture(str(run_dir / "overhead.mp4"))
    assert cap.isOpened() and cap.read()[0]
    cap.release()


# ---- Dec 1 review: short link gaps, ordinary vs emergency stops ---------------------------------------------------
def _drive(app, seconds, robot="blue"):
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        app.tick(1 / 30)
        out.append(app.cmds[robot])
        time.sleep(1 / 60)
    return out


def _moving(app, v=0.2):
    end = time.monotonic() + 5
    while app.cmds.get("blue") is None or app.cmds["blue"].vx < v:
        assert time.monotonic() < end, "the brain never drove blue"
        _drive(app, 1 / 30)
    return app.cmds["blue"].vx


def test_short_ack_gap_keeps_the_ramp(tmp_path):
    """An ack-only gap (Wi-Fi stall, link still up) does not restart the ramp: Dec 1 night the Mac's Wi-Fi stalled
    ~0.4 s every 0.53 s and restarting on each gap held every command to one accel step (run 20261202T060045Z: carry
    0.60 -> 0.26 m/s). The commands keep their speed through the gap; the stall is said once (throttled)."""
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    link = app.link = _AckLink()
    app.link_status = link.status
    try:
        with app.lock:
            assert app._start_test({"test": "push_ball", "robot": "blue"})["ok"]
        _moving(app)
        before = _drive(app, 0.1)[-1]
        role = app.brains["blue"].role
        link.gap = True
        gap = _drive(app, 0.5)
        assert max(abs(c.vx) for c in gap) >= 0.8 * abs(before.vx) > 0.1, (before, gap[:3])   # not collapsed to zero
        link.gap = False
        _drive(app, 0.1)
        assert app.mode == "push_ball" and app.brains["blue"].role == role and "blue" not in app.link_lost
        assert not any("NO LINK" in e["msg"] for e in app.events)
        said = [e["msg"] for e in app.events if "Wi-Fi stall" in e["msg"]]
        assert said == ["BLUE: no acks 0.5 s (Wi-Fi stall)"]       # visible, once (throttled, moving only)
        assert not any("ramp restarted" in e["msg"] for e in app.events)
    finally:
        app.close()


class _CountLink(_AckLink):
    def __init__(self):
        super().__init__()
        self.stops = 0

    def stop_all(self, burst=3):
        self.stops += 1


def _zero(c):
    return (c.vx, c.vy, c.wz) == (0, 0, 0)


def test_a_player_down_stops_every_robot_hard_but_p_ramps(idle):
    """A fall / Mark fallen / robot latch / E-STOP pausing a match is an emergency: zero burst and every robot's ramp
    memory at zero (the paused zero bypasses the guards; a fallen robot lost > opp_keep_s is no obstacle). The
    operator's P is an ordinary stop: no burst, the ramp memory kept, so the paused zero ramps down."""
    app = idle
    link = app.link = _CountLink()
    app.link_status = link.status
    with app.lock:
        assert app._play_action("play_here", {})["ok"]
        app.flow._set("play", time.monotonic())
        app.prev["red"] = fcapp.Cmd(0.5, 0.0, 0.3)
        assert app._play_action("pause", {})["ok"]
        assert link.stops == 0 and app.prev["red"].vx == 0.5                     # P: ramped
        assert app._play_action("resume", {})["ok"]
        app.flow._set("play", time.monotonic())
        app._latch("blue", "robot", confirmed=True, reason="fallen")
        assert app.flow.phase == "paused" and link.stops == 1
        assert _zero(app.prev["red"]) and _zero(app.prev["blue"])                 # nothing coasts
    app.tick(1 / 30)
    assert _zero(app.cmds["red"])


def test_mode_switch_and_edge_abort_are_hard_stops(idle):
    app = idle
    link = app.link = _CountLink()
    app.link_status = link.status
    with app.lock:
        assert app._play_action("play_here", {})["ok"]
        app.prev["blue"] = fcapp.Cmd(0.6, 0.0, 0.0)
        r = app.start_mode("goalie", "blue", None, True)
        assert r["ok"] and r["ended"] and link.stops == 1 and _zero(app.prev["blue"])   # new mode ramps from zero
        app._finish("done")
        assert app._start_test({"test": "step", "robot": "blue", "vx": 0.2, "seconds": 1.5})["ok"]
        app.test["phase"] = "cmd"
        app.prev["blue"] = fcapp.Cmd(0.2, 0.0, 0.0)
        now = time.monotonic()
        past = RobotObs("blue", Pose(app.field.length / 2 + 0.2, 0.0, 0.0), now)
        app._check_test(World(now, None, {"blue": past}), now)
        assert link.stops == 2 and _zero(app.prev["blue"]) and app.test is None   # past the edge: hard, run over
        assert app.last_summary["result"] == "edge"


def test_ordinary_stops_ramp_down_and_the_operator_stop_is_instant(tmp_path):
    """A run ending by itself (full time, goal reached, ...) is an ordinary stop: idle zeros ramp down at decel from
    what went out. Space (App.stop) is an emergency: zero on the next tick."""
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        app.params.update(decel_vx=1.2)
        with app.lock:
            assert app._start_test({"test": "push_ball", "robot": "blue"})["ok"]
        v0 = _moving(app)
        with app.lock:
            app._finish("done")
        down = _drive(app, 1.0)
        assert app.mode == "idle" and (down[-1].vx, down[-1].vy, down[-1].wz) == (0, 0, 0) and down[-1].tag == "idle"
        seq = [v0] + [c.vx for c in down]
        assert 0.0 < down[0].vx < v0 and all(a - b <= 1.2 / 30 + 1e-6 for a, b in zip(seq, seq[1:]))   # ramped
    finally:
        app.close()
    app = App("sim", runs_root=tmp_path / "runs2", presets_dir=tmp_path / "presets")
    try:
        with app.lock:
            assert app._start_test({"test": "push_ball", "robot": "blue"})["ok"]
        _moving(app)
        app.stop()
        assert _drive(app, 1 / 30)[0] == fcapp.Cmd.stop("idle")                          # Space: zero at once
    finally:
        app.close()


# ---------------------------------------------------------------- E-STOP over ssh (Dec 2 red: no bridge listening)
ESTOP_SSH_OUT = ('{"ok":true,"estop":"ssh","latch":"written","killed":[4242],"bridge":"none","stack":"kept",'
                 '"legs":"off (confirmed: no leg controller active)","elapsed":3.1,'
                 '"msg":"E-STOP over ssh: legs off (confirmed: no leg controller active); latch written; ready/getup cancelled"}\n')


def _real_robot_app(tmp_path, monkeypatch, finish_ok_after_kill=False, estop_out=ESTOP_SSH_OUT):
    """A real-robot App (no sim, link off) whose streamed op (Ready) runs until killed, and whose subprocess.run
    answers fcctl estop / status like the Pi. Returns (app, runs, procs)."""
    runs, procs = [], []
    estop_gate = threading.Event()

    def fake_run(cmd, **kw):
        runs.append(cmd)
        if cmd[-1].endswith("fcctl.sh estop"):
            estop_gate.wait(2)
            return fcapp.subprocess.CompletedProcess(cmd, 0, estop_out, "")
        return fcapp.subprocess.CompletedProcess(cmd, 0, "{}\n", "")

    class Proc:   # fcctl ready stuck in the software stand: prints, then waits until the app kills its ssh
        def __init__(self, cmd, **kw):
            self.cmd, self.killed = cmd, threading.Event()
            self.stdout = self._lines()
            procs.append(self)

        def _lines(self):
            yield '{"phase":"begin","ok":true,"elapsed":0.1,"msg":"profile stock"}\n'
            yield '{"phase":"waiting_operator","ok":true,"elapsed":9.0,"msg":"software stand retry 4: controller manager not answering yet"}\n'
            self.killed.wait(5)
            if finish_ok_after_kill:   # the Pi's last line raced the kill: a "success" must still not clear the latch
                yield '{"phase":"ready","ok":true,"elapsed":12.0,"msg":"ready to play","done":true}\n'

        def wait(self):
            return 0 if finish_ok_after_kill else -9

        def kill(self):
            self.killed.set()

    monkeypatch.setattr(fcapp.subprocess, "run", fake_run)
    monkeypatch.setattr(fcapp.subprocess, "Popen", Proc)
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    app.sim = None                                                    # pretend real robots, link off
    monkeypatch.setattr(app, "_ssh_via", lambda rid, cmd, state=None: cmd)
    app._test_estop_gate = estop_gate
    return app, runs, procs


@pytest.mark.parametrize("finish_ok_after_kill", [False, True])
def test_estop_without_a_bridge_goes_over_ssh_and_cancels_the_running_ready(tmp_path, monkeypatch, finish_ok_after_kill):
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch, finish_ok_after_kill)
    try:
        assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True})["ok"]
        assert wait(lambda: (app.ops["blue"].get("progress") or {}).get("phase") == "waiting_operator", 2)
        t0 = time.monotonic()
        r = app.estop("blue")
        assert time.monotonic() - t0 < 0.1                              # the press stays ms-fast
        assert r["ok"] and r["ssh"] == ["blue"] and procs[0].killed.is_set()   # its ssh killed at once
        e = app.estops["blue"]
        assert e["by"] == "operator" and e.get("ssh_sending") is True
        assert "sent over ssh (no bridge)" in app.state()["estop"]["blue"]["text"]
        assert any("E-STOP blue: bridge not up, sending fcctl estop over ssh, ready cancelled" in ev["msg"]
                   for ev in app.events)
        assert wait(lambda: not app.ops["blue"]["running"], 2)
        op = app.ops["blue"]
        assert op["rc"] != 0 and "cancelled by E-STOP" in op["progress"]["error"], op
        app._test_estop_gate.set()
        assert wait(lambda: not app._estop_ssh["blue"]["running"], 2)
        assert any(c[-1] == "bash ~/fc-v1/robot/fcctl.sh estop" for c in runs)
        assert "ControlMaster=no" in next(c for c in runs if c[-1].endswith("estop"))
        e = app.estops["blue"]                                          # the latch is kept: the Ready never re-arms it
        assert e["confirmed"] and e["legs_off"] and e["ssh"]["ok"] and app.halted("blue") == "estopped"
        assert any("sent over ssh: off (confirmed: no leg controller active), ready cancelled" in ev["msg"]
                   for ev in app.events)
        assert "legs off, latched" in app.state()["estop"]["blue"]["text"]
        time.sleep(0.1)
        assert "blue" in app.estops                                     # no late success clears it
    finally:
        app._test_estop_gate.set()
        app.close()


def test_estop_over_ssh_failure_says_press_again(tmp_path, monkeypatch):
    out = '{"ok":false,"legs":"NOT confirmed off: controller manager not answering yet","msg":"E-STOP over ssh: legs NOT confirmed off"}\n'
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch, estop_out=out)
    try:
        app._test_estop_gate.set()
        r = app.estop("blue")                                           # no op running, link off: ssh anyway
        assert r["ssh"] == ["blue"]
        assert wait(lambda: not app._estop_ssh["blue"]["running"], 2)
        e = app.estops["blue"]
        assert not e["confirmed"] and e["ssh"]["ok"] is False
        assert "E-STOP over ssh NOT CONFIRMED" in app.state()["estop"]["blue"]["text"]
        assert any("NOT CONFIRMED" in ev["msg"] and "press E-STOP again" in ev["msg"] for ev in app.events)
    finally:
        app.close()


def test_get_up_waits_for_an_estop_still_on_its_way_over_ssh(tmp_path, monkeypatch):
    """Dec 3 review: an fcctl estop still connecting (a slow or fallback ssh) when the operator confirmed Get up landed
    on the robot seconds later and dropped it mid-stand. The stand is refused until that stop has ended."""
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch)
    try:
        assert app.estop("blue")["ssh"] == ["blue"]                     # held by the gate: still on its way
        assert app._estop_ssh["blue"]["running"]
        for op in ("getup", "ready"):
            r = app.robot_op({"robot": "blue", "op": op, "confirm": True})
            assert not r["ok"] and "still on its way over ssh" in r["error"] and "nothing moved" in r["error"], r
        assert not (app.ops.get("blue") or {}).get("running")
        app._test_estop_gate.set()
        assert wait(lambda: not app._estop_ssh["blue"]["running"], 2)
        r = app.robot_op({"robot": "blue", "op": "getup", "confirm": True})
        assert "on its way" not in str(r.get("error", "")), r           # the stop has landed: the usual rules decide
    finally:
        app.close()


def test_estop_ssh_plan_only_without_acks_or_with_an_op_in_flight(tmp_path, monkeypatch):
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch)
    try:
        app.link = object()                                             # link on (only "is not None" is read here)
        app._lstat = {"blue": {"connected": True}, "red": {"connected": False}}
        with app.lock:
            assert app._estop_ssh_plan(["blue", "red"]) == [("red", "bridge not up", None)]
            app.ops["blue"] = {"op": "ready", "home": True, "running": True}
            plan = app._estop_ssh_plan(["blue"])
            assert plan == [("blue", "home in flight", app.ops["blue"])]
            app.ops["blue"] = {"op": "down", "running": True}             # Lie down reads the latch on the Pi itself
            assert app._estop_ssh_plan(["blue"]) == []
    finally:
        app.link = None
        app.close()


class _EstopLink:   # a link whose robot acks nothing: estop() only needs .estop
    def estop(self, ids, burst=5, gap_s=0.02):
        return list(ids)


def _estop_runs(runs):
    return [c for c in runs if c[-1].endswith("fcctl.sh estop")]


def test_unconfirmed_estop_goes_over_ssh_by_itself(tmp_path, monkeypatch):
    """Dec 3 audit: a bridge that died < CONNECTED_AGE_S before the press still looked linked, so the press sent no
    fcctl estop: a 5-packet burst, ESTOP_RESEND_S of resends, then only "NOT CONFIRMED: press again". The loop now
    sends the ssh e-stop itself, once per press, ESTOP_SSH_AFTER_S after a press no ack confirmed."""
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch)
    try:
        app._test_estop_gate.set()
        app.link, app._lstat = _EstopLink(), {"blue": {"connected": True}, "red": {"connected": True}}
        assert app.estop("blue")["ssh"] == []                           # looked linked, no op: UDP only
        t = app.estops["blue"]["t"]
        with app.lock:
            app._estop_escalate(t + fcapp.ESTOP_SSH_AFTER_S - 0.1)
            assert "blue" not in app._estop_ssh
            app._lstat["blue"]["connected"] = False                     # (its acks have aged out by now)
            app._estop_escalate(t + fcapp.ESTOP_SSH_AFTER_S)
        assert wait(lambda: not app._estop_ssh["blue"]["running"], 2)
        e = app.estops["blue"]
        assert e["confirmed"] and e["legs_off"] and e["ssh"]["ok"] and len(_estop_runs(runs)) == 1
        assert any("E-STOP blue: bridge not up, sending fcctl estop over ssh" in ev["msg"] for ev in app.events)
        app.estops["blue"]["confirmed"] = False
        with app.lock:
            app._estop_escalate(t + 30.0)                               # once per press
        assert not app._estop_ssh["blue"]["running"] and len(_estop_runs(runs)) == 1
        # a press an ack confirmed in time, a press the operator has since confirmed a Get up over (that op re-arms
        # it), dry-run ops and the sim: no ssh
        assert app.estop("red")["ssh"] == []
        t = app.estops["red"]["t"]
        with app.lock:
            app.estops["red"]["confirmed"] = True
            app._estop_escalate(t + 30.0)
            app.estops["red"]["confirmed"] = False
            app.ops["red"] = {"op": "getup", "running": True, "t_confirm": t + 0.5}
            app._estop_escalate(t + 30.0)
            app.ops.pop("red")
            app.dry_run_ops = True
            app._estop_escalate(t + 30.0)
            app.dry_run_ops, app.sim = False, object()
            app._estop_escalate(t + 30.0)
            app.sim = None
            assert "red" not in app._estop_ssh and len(_estop_runs(runs)) == 1
            app._estop_escalate(t + 30.0)                               # (and with none of them: sent)
        assert wait(lambda: not app._estop_ssh["red"]["running"], 2) and len(_estop_runs(runs)) == 2
        assert any("E-STOP red: not confirmed by the bridge, sending fcctl estop over ssh" in ev["msg"] for ev in app.events)
    finally:
        app.link = None
        app.close()


def test_a_later_estop_press_gets_its_own_ssh_and_only_that_confirms_it(tmp_path, monkeypatch):
    """A press while an earlier press's fcctl estop still ran started no ssh, and the earlier result then marked the
    later press confirmed. A result confirms only the press it was sent for; the later press gets its own ssh when
    the running one ends."""
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch)           # link off: every press goes over ssh
    try:
        assert app.estop("blue")["ssh"] == ["blue"]                     # running (the fake Pi waits for the gate)
        t1 = app.estops["blue"]["t"]
        assert app.estop("blue")["ssh"] == []                           # pressed again meanwhile
        e = app.estops["blue"]
        assert e["t"] > t1 and e["ssh_sending"] and e["ssh_due"] == "bridge not up"
        assert "sent over ssh" in app.state()["estop"]["blue"]["text"]
        with app.lock:
            app._estop_escalate(e["t"] + 30.0)                          # one fcctl estop per robot at a time
        assert len(_estop_runs(runs)) == 1
        app._test_estop_gate.set()
        assert wait(lambda: not app._estop_ssh["blue"]["running"], 2)
        assert not e["confirmed"] and "ssh" not in e and app.estops["blue"] is e   # the first result is not its own
        with app.lock:
            app._estop_escalate(time.monotonic())
        assert wait(lambda: app._estop_ssh["blue"]["t"] == e["t"] and not app._estop_ssh["blue"]["running"], 2)
        assert e["confirmed"] and e["ssh"]["ok"] and not e["ssh_sending"] and len(_estop_runs(runs)) == 2
    finally:
        app._test_estop_gate.set()
        app.close()


def test_estop_in_sim_never_uses_ssh(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(fcapp.subprocess, "run", lambda cmd, **kw: calls.append(cmd))
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        assert app.estop("blue")["ssh"] == [] and calls == []
        with app.lock:
            app.estops["blue"]["confirmed"] = False
            app._estop_escalate(time.monotonic() + 30.0)
        assert "blue" not in app._estop_ssh and calls == []
    finally:
        app.close()


def test_acks_say_legs_off_only_on_evidence(tmp_path, monkeypatch):
    app, runs, procs = _real_robot_app(tmp_path, monkeypatch)
    try:
        app._test_estop_gate.set()
        with app.lock:
            app._latch("blue", "operator", confirmed=False, t=time.monotonic() - 0.01)
        app._health_watch({"blue": {"estopped": True, "ack_age": 0.0, "extra": {"legs_off": False}}})
        e = app.estops["blue"]
        assert e["confirmed"] and e["legs_off"] is False
        assert "legs off NOT confirmed yet" in app.state()["estop"]["blue"]["text"]
        assert any("legs off NOT confirmed yet" in ev["msg"] for ev in app.events)
        app._health_watch({"blue": {"estopped": True, "ack_age": 0.0, "extra": {"legs_off": True}}})
        assert e["legs_off"] is True and "legs off, latched" in app.state()["estop"]["blue"]["text"]
        assert any("legs off confirmed" in ev["msg"] for ev in app.events)
    finally:
        app.link = None
        app.close()


def test_link_or_camera_loss_pauses_a_match(idle):
    """Run 20261202T114551Z: both links lost ~9 s in, the camera picture gone, and the clock ran to full time 0-0.
    A playing robot without its link for LINK_PAUSE_S pauses the match like a fall (Resume can go on without it, no
    re-pause). A shorter drop (a Wi-Fi roam on eduroam) holds that robot at zero and play goes on by itself (owner
    Dec 3: no hair trigger). No playing robot seen for KICKOFF_ABSENT_S (camera lost) pauses it too."""
    from fc.app import LINK_PAUSE_S
    app = idle
    with app.lock:
        assert app._play_action("play_here", {})["ok"]
        f, now = app.flow, time.monotonic()
        f._set("play", now)
        app.link = object()
        ok, lost = {"blue": {"connected": True}, "red": {"connected": True}}, {"blue": {"connected": True}, "red": {"connected": False}}
        try:
            app._link_watch(ok, now)
            assert f.phase == "play"
            app._link_watch(lost, now)                         # a blip: red held at zero, the match goes on
            assert f.phase == "play" and "red" in app.link_lost and app._link_gate("red", now) == "no_link"
            app._link_watch(lost, now + LINK_PAUSE_S - 0.1)
            assert f.phase == "play"
            app._link_watch(ok, now + LINK_PAUSE_S - 0.05)     # back in time: no pause, and the count starts again
            assert f.phase == "play" and "red" not in app.link_lost
            app._link_watch(lost, now + 10.0)
            app._link_watch(lost, now + 10.0 + LINK_PAUSE_S - 0.1)
            assert f.phase == "play"
            app._link_watch(lost, now + 10.0 + LINK_PAUSE_S)   # gone for good: paused
            assert f.phase == "paused" and f.pause_why == "RED NO LINK"
            assert f.resume(now) and f.phase == "countdown"
            app._link_watch(lost, now + 30.0)   # still lost: no re-pause
            assert f.phase == "countdown"
            # The link goes while the match is ALREADY paused (a Get up restarts that robot's bridge) and stays down
            # past LINK_PAUSE_S: P reads "Resume without RED", the operator knows. Resume is not paused again one
            # tick later (was: the first Resume re-paused, the second worked).
            app._link_watch(ok, now + 31.0)
            assert f.pause(now + 32.0, "Paused by the operator (P)")
            app._link_watch(lost, now + 33.0)
            app._link_watch(lost, now + 33.0 + LINK_PAUSE_S + 1.0)
            assert f.phase == "paused" and f.pause_why.startswith("Paused by the operator")
            assert app._play_action("resume", {})["ok"] and f.phase == "countdown"
            app._link_watch(lost, now + 60.0)
            assert f.phase == "countdown" and "red" in app.link_lost
            # back, and a fresh drop during play pauses again after LINK_PAUSE_S
            app._link_watch(ok, now + 61.0)
            f._set("play", now + 61.0)
            app._link_watch(lost, now + 62.0)
            app._link_watch(lost, now + 62.0 + LINK_PAUSE_S)
            assert f.phase == "paused" and f.pause_why == "RED NO LINK"
            # a drop in a goal pause (or the kickoff walk / a restart) is not a pause yet; it is once play goes on
            assert app._play_action("resume", {})["ok"]
            app._link_watch(ok, now + 70.0)
            f._set("goal", now + 70.0)
            app._link_watch(lost, now + 71.0)
            app._link_watch(lost, now + 71.0 + LINK_PAUSE_S + 1.0)
            assert f.phase == "goal"
            f._set("countdown", now + 78.0)
            app._link_watch(lost, now + 78.1)
            assert f.phase == "paused" and f.pause_why == "RED NO LINK"
            assert f.resume(now) and f.phase == "countdown"
        finally:
            app.link = None
            app.link_lost.clear()
        app._seen_t = {"blue": now - 1.0, "red": now - 9.0}       # one robot unseen: plays on
        app._flow_tick(None, now, [])
        assert f.phase == "countdown"
        app._seen_t = {"blue": now - fcapp.KICKOFF_ABSENT_S - 0.1, "red": now - 9.0}
        app._flow_tick(None, now, [])
        assert f.phase == "paused" and f.pause_why.startswith("NO CAMERA")


def test_warmup_clears_the_last_match_score(idle):
    app = idle
    app.last_match = {"score": {"blue": 2, "red": 0}}
    assert app.warmup()["ok"] and app.last_match is None


def test_nothing_replaces_a_live_match_unasked(idle):
    """Dec 2 audit: free play, a test run, /action go or a preset load mid-match ended it as "replaced" (or reset
    its match_s under it). Only End match / Restart (both ask) or full time end a match."""
    from fc import ops
    app = idle
    with app.lock:
        assert app._play_action("play_here", {})["ok"]
    f = app.flow
    assert not ops.call(app, "freeplay.start")["ok"]
    assert not app.action({"action": "go"})["ok"]
    assert not app.action({"action": "test", "test": "goto", "robot": "blue"})["ok"]
    assert not app.preset({"op": "load", "name": "play"})["ok"] and not app.preset({"op": "base"})["ok"]
    assert app.flow is f and app.mode == "match"

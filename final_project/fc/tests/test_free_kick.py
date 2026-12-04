"""Free kick before the first kickoff: MatchFlow stages and results, first-ball hold, and the whole path through
App("sim") (kick request -> sim emulator -> leg_kick -> judge -> kickoff -> play)."""
import math
import random
import time as _time
from pathlib import Path

import pytest

from fc.core import Ball, Pose, RobotCfg, RobotObs, World, load_field
from fc.play import (FIRST_BALL_HOLD_S, FK_ACK_S, FK_REARM_MAX, FLOW_DEFAULTS, PAW, STOP_ACTION, WALK_VX, MatchFlow,
                     action_label)

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's

F = load_field(TEST_FIELD)
BLUE = RobotCfg("blue", "blue", 10, "mts", "stock")
RED = RobotCfg("red", "red", 11, "", "stock")
P = {**FLOW_DEFAULTS, "match_s": 60.0, "countdown_s": 1.0, "ball_settle_s": 0.5, "free_kick": "blue"}
DT = 1 / 30
HL = F.length / 2
GOALIE = (HL - 0.25, 0.0, math.pi)          # red keeper on its guard line


def fk_flow(kicker="blue", seed=3, robots=(BLUE, RED)):
    return MatchFlow(list(robots), F, 0.0, free_kick=kicker, rng=random.Random(seed), params=P)


def scene(t, poses, ball=None, vel=(0.0, 0.0)):
    return World(t, Ball(ball[0], ball[1], vel[0], vel[1], t) if ball else None,
                 {rid: RobotObs(rid, Pose(*p), t) for rid, p in poses.items()})


def status(f, phase, why=None):
    return {"blue": {"id": f.fk["id"], "side": f.fk["foot"], "phase": phase, "why": why,
                     "ok": True if phase == "done" else None if phase in ("switching", "blending", "playing",
                                                                         "returning") else False, "ms": 0}}


def step(f, t, t1, poses, ball=None, vel=(0.0, 0.0), debug=None, goals=None, kicks=None, out=None):
    """30 Hz from t to t1 with a fixed scene; goals only on the first tick. Returns (events, t)."""
    evs, first = [], True
    while t < t1 - 1e-9:
        evs += f.update(t, DT, scene(t, poses, ball, vel), debug or {}, list(goals or []) if first else [], P,
                        out=out, kicks=kicks)
        first = False
        t += DT
    return evs, t


def to_kick(f):
    """walk -> place (armed after FK_ARM_DELAY_S) -> KICK -> kick with an ideal kicker and ball. (t, poses, ball)"""
    fk = f.fk
    poses = {fk["krid"]: fk["spot"], fk["grid"]: GOALIE if fk["goalie"] == "red" else (-GOALIE[0], 0.0, 0.0)}
    assert f.phase == "free_kick" and fk["stage"] == "walk"
    _, t = step(f, 0.0, 0.5, poses, ball=(0.0, 0.9))
    assert fk["stage"] == "walk"                                    # not there yet (no goto done)
    _, t = step(f, t, t + DT, poses, ball=(0.0, 0.9), debug={fk["krid"]: {"done": True}})
    assert fk["stage"] == "place"
    _, t = step(f, t, t + 1.0, poses, ball=fk["ball"])
    assert fk["stage"] == "place" and fk["ball_off_m"] < 0.01 and f.ball_ok     # no time limit: waits for KICK
    assert fk["arm"] and f.command("blue") == ("kick", {"id": fk["id"], "side": "right", "fire": False})   # armed
    assert f.force_start(t) and fk["stage"] == "kick"                           # the operator's KICK: no countdown
    assert f.command("blue") == ("kick", {"id": fk["id"], "side": "right", "fire": True})
    return t, poses, fk["ball"]


# ---- geometry and stages -------------------------------------------------------------------------------------
def test_free_kick_geometry_puts_the_paw_on_the_ball_spot_and_aims_off_centre():
    f = fk_flow()
    fk = f.fk
    assert f.phase == "free_kick" and fk["kicker"] == "blue" and fk["goalie"] == "red" and fk["foot"] == "right"
    bx, by = fk["ball"]
    assert bx == pytest.approx(HL - P["free_kick_dist_m"]) and by == 0.0       # on the goal centre line
    x, y, psi = fk["spot"]
    px, py = PAW["right"]
    assert x + math.cos(psi) * px - math.sin(psi) * py == pytest.approx(bx)     # the paw target lands on the spot
    assert y + math.sin(psi) * px + math.cos(psi) * py == pytest.approx(by)
    assert abs(fk["aim_y"]) == P["free_kick_aim_m"]
    assert math.tan(psi) == pytest.approx(fk["aim_y"] / P["free_kick_dist_m"])  # facing the aim point on the line
    assert f.command("blue") == ("goto", (x, y, psi, WALK_VX))
    # the goalie: on its goal line, out of position on the side away from the aim, until the ball is kicked
    kx, ky, kyaw = fk["keeper"]
    assert f.command("red") == ("goto", (kx, ky, kyaw, WALK_VX))
    assert kx == pytest.approx(HL - P["free_kick_keeper_dist_m"]) and ky * fk["aim_y"] < 0
    assert abs(ky) == P["free_kick_keeper_y_m"] and abs(fk["aim_y"]) == pytest.approx(0.15)
    assert f.waiting() == ["Blue to the free-kick spot"]
    r = fk_flow("red")                                                          # mirrored: blue keeps the west goal
    assert r.fk["ball"][0] == pytest.approx(-HL + P["free_kick_dist_m"]) and r.command("blue")[0] == "goto"


def test_place_stage_gate_on_the_live_paw_and_waiting_words():
    f = fk_flow()
    fk = f.fk
    poses = {"blue": fk["spot"], "red": GOALIE}
    step(f, 0.0, DT, poses, debug={"blue": {"done": True}})
    assert fk["stage"] == "place" and f.command("blue") == ("stop", "fk_place")
    _, t = step(f, 0.0, 0.3, poses)                                            # ball unseen
    assert f.waiting() == ["ball at Blue's right paw, then KICK"] and fk["ball_off_m"] is None
    _, t = step(f, t, t + 2.0, poses, ball=(fk["ball"][0] + 0.08, fk["ball"][1]))
    assert fk["stage"] == "place" and f.waiting() == ["ball at Blue's right paw (8 cm off), then KICK"]
    assert f.json(t, P)["free_kick"]["ball_off_m"] == pytest.approx(0.08, abs=1e-3)
    moved = (fk["spot"][0] - 0.10, fk["spot"][1], fk["spot"][2])               # the robot stopped 10 cm short
    _, t = step(f, t, t + 2.0, {"blue": moved, "red": GOALIE}, ball=fk["ball"])
    assert fk["stage"] == "place"                                               # the gate follows the live pose
    tgt = f.json(t, P)["free_kick"]["ball_target"]
    _, t = step(f, t, t + 1.0, {"blue": moved, "red": GOALIE}, ball=tuple(tgt))
    assert fk["stage"] == "place" and f.ball_ok                                 # in place; KICK starts it


def test_go_now_in_the_place_stage_skips_the_ball_gate():
    f = fk_flow()
    assert not f.force_start(0.0)                                               # walk: nothing to skip
    step(f, 0.0, DT, {"blue": f.fk["spot"], "red": GOALIE}, debug={"blue": {"done": True}})
    assert f.fk["stage"] == "place" and f.force_start(0.1) and f.fk["stage"] == "kick"   # KICK fires at once
    assert f.phase == "free_kick" and f.fk["t_sent"] == 0.1


# ---- results -------------------------------------------------------------------------------------------------
def test_goal_does_not_count_and_the_kicker_gets_the_first_ball():
    f = fk_flow()
    t, poses, b = to_kick(f)
    kid = f.fk["id"]
    assert f.command("blue") == ("kick", {"id": kid, "side": "right", "fire": True}) and action_label({}, "kick") == "kicking"
    _, t = step(f, t, t + 1.0, poses, ball=b, kicks=status(f, "blending"))
    assert f.fk["stage"] == "kick" and f.waiting() == ["kick"]
    evs, t = step(f, t, t + DT, poses, ball=(HL + 0.2, 0.1), goals=["blue"], kicks=status(f, "playing"))
    assert evs == ["free_kick:goal"] and f.fk["result"] == "goal" and f.fk["winner"] == "blue"
    assert f.score == {"blue": 0, "red": 0} and f.goals == []                   # a free-kick goal is not a match goal
    assert f.command("blue") == ("kick", {"id": kid, "side": "right", "fire": True})   # the clip runs on: no abort
    assert f.command("red") == ("stop", "fk_result")
    _, t = step(f, t, t + 30.0, poses, ball=(HL + 0.2, 0.1), kicks=status(f, "done"))
    assert f.phase == "free_kick" and f.fk["stage"] == "result"                 # no time limit: waits for the operator
    assert f.end_free_kick(t) and f.phase == "kickoff" and f.fb_due == "blue"   # END FREE KICK
    j = f.json(t, P)["free_kick"]
    assert j["result"] == "goal" and j["winner"] == "blue" and j["kick"]["phase"] == "done"   # kept for the UI
    # the first kickoff: both walk to their spots, the ball goes nearer the winner (blue: west), then play
    assert f.ball_spot == (-P["free_kick_ball_m"], 0.0) and f.json(t, P)["ball_spot"] == [-0.4, 0.0]
    done = {"blue": {"done": True}, "red": {"done": True}}
    poses = {"blue": (-0.7, 0.0, 0.0), "red": (0.7, 0.0, math.pi)}           # at the kickoff spots
    evs, t = step(f, t, t + 2.0, poses, ball=(0.0, 0.0), debug=done)         # ball on the centre: not the spot
    assert f.phase == "kickoff" and f.waiting() == ["ball 40 cm toward Blue"]
    evs, t = step(f, t, t + 3.0, poses, ball=(-0.4, 0.0), debug=done)
    assert "play" in evs and f.phase == "play"
    assert f.command("red") == ("brain", "auto") and f.command("blue") == ("brain", "auto")   # no hold: all play
    assert f.ball_spot == (0.0, 0.0) and f.fb_due is None and f.json(t, P)["first_ball"] is None


def test_saved_when_the_keeper_was_near_and_the_ball_came_back():
    f = fk_flow()
    t, poses, b = to_kick(f)
    kicks = status(f, "playing")
    _, t = step(f, t, t + 0.3, poses, ball=b, kicks=kicks)
    for x in (b[0] + 0.2, b[0] + 0.4, 1.0):                                     # rolls at the keeper (1.09, 0)
        _, t = step(f, t, t + 0.1, poses, ball=(x, 0.0), vel=(1.0, 0.0), kicks=kicks)
    assert f.fk["stage"] == "kick" and f.fk["near"]
    evs, t = step(f, t, t + 0.2, poses, ball=(0.8, 0.0), vel=(-0.5, 0.0), kicks=kicks)
    assert evs == ["free_kick:saved"] and f.fk["winner"] == "red" and f.fk["why"] == "ball came back out"


def test_missed_when_the_ball_stops_wide_and_the_keeper_never_came():
    f = fk_flow()
    t, poses, b = to_kick(f)
    kicks = status(f, "playing")
    _, t = step(f, t, t + 0.3, poses, ball=(b[0] + 0.3, 0.4), vel=(0.8, 0.4), kicks=kicks)
    evs, t = step(f, t, t + 1.5, poses, ball=(1.0, 0.9), kicks=kicks)
    assert evs == ["free_kick:missed"] and f.fk["winner"] == "red" and not f.fk["near"]
    assert f.fk["why"] == "ball stopped outside the goal"


def test_missed_when_the_clip_played_and_the_ball_never_moved():
    f = fk_flow()
    t, poses, b = to_kick(f)
    _, t = step(f, t, t + 4.0, poses, ball=b, kicks=status(f, "playing"))
    assert f.fk["stage"] == "kick"
    evs, t = step(f, t, t + 1.2, poses, ball=b, kicks=status(f, "done"))
    assert evs == ["free_kick:missed"] and f.fk["winner"] == "red"


def test_failed_kicks_give_no_winner_and_a_normal_kickoff():
    f = fk_flow()                                                               # the robot refused the id
    t, poses, b = to_kick(f)
    evs, t = step(f, t, t + DT, poses, ball=b, kicks=status(f, "refused", "walker not the only leg controller"))
    assert evs == ["free_kick:failed"] and f.fk["winner"] is None and "walker" in f.fk["why"]
    assert f.command("blue") == ("stop", "fk_result")                           # not asking: the app aborts
    _, t = step(f, t, t + 2.5 + DT, poses, ball=b, kicks=status(f, "refused"))
    assert f.fk["stage"] == "result" and f.end_free_kick(t) and f.phase == "kickoff" and f.fb_due is None
    g = fk_flow()                                                               # no status at all (old bridge)
    t, poses, b = to_kick(g)
    evs, t = step(g, t, t + FK_ACK_S + 0.1, poses, ball=b, kicks={"blue": None})
    assert evs == ["free_kick:failed"] and g.fk["why"] == "no kick status from the robot"


def test_a_clip_that_was_asked_for_but_never_ran_is_failed_not_missed():
    """The bridge says "playing" when it publishes the clip request, before the clip runs. A clip that never starts
    ends "failed" on the bridge up to ~16 s after the request: that decides, never a "missed" for the goalie
    (review F1: the old 12 s cap gave red the first ball for a kick that never happened)."""
    f = fk_flow()
    t, poses, b = to_kick(f)
    t0 = t
    _, t = step(f, t, t0 + 13.0, poses, ball=b, kicks=status(f, "playing"))
    assert f.fk["stage"] == "kick" and f.fk["result"] is None                   # still waiting for the bridge
    _, t = step(f, t, t0 + 16.0, poses, ball=b, kicks=status(f, "returning", "clip never started"))
    evs, t = step(f, t, t + DT, poses, ball=b, kicks=status(f, "failed", "clip never started"))
    assert evs == ["free_kick:failed"] and f.fk["winner"] is None


def test_a_robot_rejoining_after_get_up_does_not_abandon_the_free_kick():
    """Get up / Ready mid free kick, then Resume: the app holds the robot at zero for 2 s ("rejoining"). The walk
    waits for it instead of ending the free kick (review LF-1)."""
    f = fk_flow()
    evs, t = step(f, 0.0, 1.0, {"blue": f.fk["spot"], "red": GOALIE}, out={"blue": "rejoining"})
    assert evs == [] and f.fk["stage"] == "walk" and f.fk["result"] is None


def test_unclear_when_the_ball_is_lost_after_it_moved():
    f = fk_flow()
    t, poses, b = to_kick(f)
    kicks = status(f, "playing")
    _, t = step(f, t, t + 0.2, poses, ball=(b[0] + 0.3, 0.0), vel=(1.0, 0.0), kicks=kicks)
    evs, t = step(f, t, t + 1.2, poses, ball=None, kicks=kicks)
    assert evs == ["free_kick:unclear"] and f.fk["winner"] is None
    assert f.command("blue")[0] == "kick"                                       # the kick happened: no abort


def test_abandoned_when_a_robot_drops_out_then_kickoff_without_a_hold():
    f = fk_flow()
    evs, t = step(f, 0.0, 0.5, {"blue": f.fk["spot"], "red": GOALIE}, out={"red": "no_link"})
    assert evs == ["free_kick:abandoned"] and f.fk["winner"] is None and "no_link" in f.fk["why"]
    _, t = step(f, t, t + 2.5 + DT, {"blue": f.fk["spot"], "red": GOALIE})
    assert f.end_free_kick(t) and f.phase == "kickoff" and f.fb_due is None and f.hold is None


def test_kicker_arms_in_the_place_stage_and_rearms_after_a_refusal():
    f = fk_flow()
    fk = f.fk
    step(f, 0.0, DT, {"blue": fk["spot"], "red": GOALIE}, debug={"blue": {"done": True}})
    assert fk["stage"] == "place" and not fk["arm"] and f.command("blue") == ("stop", "fk_place")   # still a moment
    _, t = step(f, DT, DT + 1.1, {"blue": fk["spot"], "red": GOALIE})
    old = fk["id"]
    assert fk["arm"] and f.command("blue") == ("kick", {"id": old, "side": "right", "fire": False})
    _, t = step(f, t, t + DT, {"blue": fk["spot"], "red": GOALIE}, kicks=status(f, "refused", "motion in the last 0.3 s"))
    assert fk["id"] != old and not fk["arm"] and fk["rearms"] == 1 and "trying again" in fk["why"]
    _, t = step(f, t, t + 1.1, {"blue": fk["spot"], "red": GOALIE})
    assert fk["arm"] and fk["stage"] == "place" and f.command("blue")[1]["fire"] is False
    # it does not switch controllers for ever beside the operator: after FK_REARM_MAX more refusals no more arming,
    # a fresh id, and KICK then does the whole kick (switch, blend, clip) as a kick without arming always did
    for n in range(2, FK_REARM_MAX + 2):
        _, t = step(f, t, t + DT, {"blue": fk["spot"], "red": GOALIE}, kicks=status(f, "failed", "kick controller not ready"))
        assert fk["rearms"] == n and not fk["arm"]
        _, t = step(f, t, t + 1.1, {"blue": fk["spot"], "red": GOALIE})
        assert fk["arm"] == (n <= FK_REARM_MAX), n
    assert "no more tries" in fk["why"] and f.command("blue") == ("stop", "fk_place")
    _, t = step(f, t, t + 5.0, {"blue": fk["spot"], "red": GOALIE})
    last = fk["id"]
    assert not fk["arm"] and fk["rearms"] == FK_REARM_MAX + 1 and fk["stage"] == "place"       # and it stays so
    assert f.force_start(t) and f.command("blue") == ("kick", {"id": last, "side": "right", "fire": True})


def test_keeper_walks_to_its_spot_then_holds_zero():
    f = fk_flow()
    fk = f.fk
    assert f.command("red")[0] == "goto"                                        # walking to its start spot
    step(f, 0.0, DT, {"blue": (0.0, 0.0, 0.0), "red": GOALIE}, debug={"red": {"done": True}})
    assert fk["keeper_set"] and f.command("red") == ("stop", "fk_keeper")       # there: no heading touch-ups


def test_end_free_kick_from_any_stage_and_the_keeper_holds_until_the_ball_moves():
    f = fk_flow()                                                               # END in the walk: no winner
    assert f.end_free_kick(0.0) and f.phase == "kickoff" and f.fb_due is None and not f.end_free_kick(0.1)
    g = fk_flow()
    t, poses, b = to_kick(g)
    assert g.command("red") == ("stop", "fk_keeper")                           # after KICK: zero until the ball moves
    _, t = step(g, t, t + 0.2, poses, ball=(b[0] + 0.3, b[1]), vel=(1.2, 0.0), kicks=status(g, "playing"))
    assert g.fk["t_move"] is not None and g.command("red") == ("brain", "defend")   # kicked: it goes for the ball
    assert g.end_free_kick(t) and g.phase == "kickoff"                         # END mid-kick: the app aborts it
    assert g.command("blue")[0] == "goto"


# ---- operator: pause / resume / reset ---------------------------------------------------------------------------
def test_pause_mid_kick_stops_asking_and_resume_restarts_with_a_new_id():
    f = fk_flow()
    t, poses, b = to_kick(f)
    old = f.fk["id"]
    assert f.pause(t, "STOP (Space)") and f.command("blue") == ("stop", "paused")   # dropped request = app abort
    assert f.resume(t + 1.0) and f.phase == "free_kick" and f.fk["stage"] == "walk"
    assert f.fk["id"] != old and f.fk["result"] is None and f.command("blue")[0] == "goto"


def test_pause_after_the_result_resumes_into_the_kickoff_with_the_winner():
    f = fk_flow()
    t, poses, b = to_kick(f)
    step(f, t, t + DT, poses, ball=(HL + 0.2, 0.0), goals=["blue"], kicks=status(f, "playing"))
    assert f.pause(t + 0.1) and f.resume(t + 0.2) and f.phase == "kickoff" and f.fb_due == "blue"


def test_resume_with_one_robot_left_goes_to_the_kickoff():
    f = fk_flow()
    assert f.pause(0.5)
    f.cfg = {"blue": BLUE}                                                      # Who plays while paused
    assert f.resume(1.0) and f.phase == "kickoff" and f.fb_due is None


def test_reset_skips_the_free_kick():
    f = fk_flow()
    assert f.reposition(0.5) and f.phase == "kickoff" and f.fb_due is None


# ---- who kicks -------------------------------------------------------------------------------------------------
def test_toss_is_seeded_and_both_teams_can_win_it():
    seen = {fk_flow("toss", seed=s).fk["kicker"] for s in range(12)}
    assert seen == {"blue", "red"}
    assert fk_flow("toss", seed=5).fk["kicker"] == fk_flow("toss", seed=5).fk["kicker"]
    assert fk_flow("toss", seed=5).fk["toss"] and not fk_flow("blue").fk["toss"]


def test_no_free_kick_with_one_robot_or_off():
    for f in (fk_flow("blue", robots=(BLUE,)), fk_flow("red", robots=(BLUE,)), fk_flow("toss", robots=(RED,)),
              fk_flow("off"), fk_flow(None)):
        assert f.fk is None and f.phase == "kickoff" and f.json(0.0, P)["free_kick"] is None
    assert MatchFlow([BLUE, RED], F, 0.0, kickoff=False, free_kick="blue").phase == "free_kick"


def test_ball_spot_nearer_the_winner_only_for_the_first_kickoff():
    f = fk_flow()
    f.fk.update(winner="red", ball_m=0.3)
    f._fk_end(0.0)
    assert f.phase == "kickoff" and f.ball_spot == (0.3, 0.0)                    # red's side is east
    f._set("play", 1.0)
    f._set("kickoff", 2.0)                                                      # the next kickoff (after a goal)
    assert f.ball_spot == (0.0, 0.0) and f.waiting()[-1] == "ball at the centre spot"
    g = fk_flow()
    g.fk.update(winner=None)                                                    # no winner: the centre spot
    g._fk_end(0.0)
    assert g.ball_spot == (0.0, 0.0)


# ---- App("sim") end to end ---------------------------------------------------------------------------------------
class Clock:
    """Fake monotonic clock for the app module: the loop runs as fast as the CPU, sim time = flow time."""

    def __init__(self):
        self.t = 5000.0

    def monotonic(self):
        return self.t

    def __getattr__(self, k):
        return getattr(_time, k)


@pytest.fixture
def sim_app(tmp_path, monkeypatch):
    import fc.app as fcapp
    clk = Clock()
    monkeypatch.setattr(fcapp, "time", clk)
    app = fcapp.App("sim", seed=7, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    app.params.update(sim_errors=0, free_kick="blue")                          # pin the sim noise: repeatable
    app.sim.set_params(app.params)
    yield app, clk
    app.close()


def run_app(app, clk, until, max_s=60.0):
    end = clk.t + max_s
    while clk.t < end:
        app.tick(DT)
        clk.t += DT
        if until():
            return True
    return False


def test_sim_free_kick_end_to_end(sim_app):
    import json
    app, clk = sim_app
    with app.lock:
        assert app._play_action("kickoff", {})["ok"]
    f = app.flow
    assert f.phase == "free_kick" and app.sim.keep_ball and f.fk["kicker"] == "blue"
    stages, start_ball = [], []

    def watch():
        if app.flow is None:
            return True
        key = app.flow.fk["stage"] if app.flow.phase == "free_kick" else app.flow.phase
        if not stages or stages[-1] != key:
            stages.append(key)
            if key == "play":
                start_ball.append(app.sim.truth()["ball"])
        return app.flow.phase == "play"

    assert run_app(app, clk, watch, 80.0), stages
    assert stages[:5] == ["walk", "place", "kick", "result", "kickoff"], stages
    assert stages[-2:] == ["countdown", "play"]
    legs = [e for e in app.sim.events if e.get("type") == "leg_kick"]
    assert len(legs) == 1 and legs[0]["hit"] and legs[0]["robot"] == "blue" and legs[0]["v"] == 1.3
    fk = f.fk
    assert fk["result"] in ("goal", "saved", "missed"), fk
    assert fk["winner"] == ("blue" if fk["result"] == "goal" else "red")
    assert app.sim.kick_status("blue")["phase"] == "done" and app.sim.kick_status("blue")["id"] == fk["id"]
    assert f.score == {"blue": 0, "red": 0}
    assert app.sim.keep_ball == (app.params.get("celebrate_style", "none") != "none")   # the match's own setting
    msgs = [e["msg"] for e in app.events]
    assert any("puts the ball at Blue's right paw" in m for m in msgs)
    assert not any("GO NOW" in m for m in msgs)                                 # the camera gate passed by itself
    assert any(x["text"].startswith("Free kick: ") for x in app.ticker.items)
    assert f.hold is None and f.ball_spot == (0.0, 0.0)                         # no hold; spot used once
    bx = start_ball[0]["x"]                                                     # the ball where play started
    assert (bx < -0.2 if fk["winner"] == "blue" else bx > 0.2), start_ball      # nearer the winner
    assert any("puts the ball on the kickoff spot" in m for m in msgs)
    run = app.test["run_dir"]
    with app.lock:
        app._play_action("end", {})
    lines = [json.loads(x) for x in open(f"{run}/events.jsonl").read().splitlines()]
    ev = [x for x in lines if x.get("type") == "free_kick"]
    assert len(ev) == 1 and ev[0]["result"] == fk["result"] and ev[0]["kicker"] == "blue" and ev[0]["foot"] == "right"


def test_sim_stop_mid_kick_aborts_the_kick(sim_app):
    app, clk = sim_app
    with app.lock:
        assert app._play_action("kickoff", {})["ok"]
    assert run_app(app, clk, lambda: app.flow.phase == "free_kick" and app.flow.fk["stage"] == "kick", 40.0)
    assert run_app(app, clk, lambda: (app.sim.kick_status("blue") or {}).get("phase") == "playing", 2.0)   # armed, fired
    kid = app.flow.fk["id"]
    assert app.kick_want == {"blue": {"id": kid, "side": "right", "fire": True}} and app.cmds["blue"].tag == "kick"
    assert app.stop()["paused"]
    assert app.sim.kick_status("blue")["phase"] == "returning"                  # back to the walker at once
    assert run_app(app, clk, lambda: app.sim.kick_status("blue")["phase"] == "aborted", 6.0)
    assert not [e for e in app.sim.events if e.get("type") == "leg_kick"]      # the clip never reached the ball
    with app.lock:
        assert app._play_action("resume", {})["ok"]
    assert app.flow.phase == "free_kick" and app.flow.fk["stage"] == "walk" and app.flow.fk["id"] != kid


def test_sim_p_while_the_kicker_is_armed_pauses_and_never_kicks(sim_app):
    """The pause key while the ball is being placed (the kicker armed in the kick pose, a hand at its paw) pauses:
    the armed kick is aborted, the leg never swings, Resume starts the free kick again. KICK is a button with no key
    (was: P fired the kick at once in this stage, match.start_now)."""
    from fc import ops
    app, clk = sim_app
    with app.lock:
        assert app._play_action("kickoff", {})["ok"]
    assert run_app(app, clk, lambda: app.flow.phase == "free_kick" and app.flow.fk["stage"] == "place", 40.0)
    kid = app.flow.fk["id"]
    app.test["fk_go"] = kid                                                     # the sim operator does not press KICK
    assert run_app(app, clk, lambda: (app.sim.kick_status("blue") or {}).get("phase") == "armed", 10.0)
    assert run_app(app, clk, lambda: False, 2.0) is False and app.sim.kick_status("blue")["phase"] == "armed"   # it waits
    with app.lock:
        av = ops.availability(app)
    p_ops = [o.name for o in ops.REGISTRY.values() if o.key == "P" and av[o.name]["enabled"]]
    assert p_ops == ["match.pause"] and av["match.kick"]["enabled"]
    assert ops.call(app, "match.pause")["ok"] and app.flow.phase == "paused"
    assert run_app(app, clk, lambda: app.sim.kick_status("blue")["phase"] == "aborted", 6.0)
    assert not [e for e in app.sim.events if e.get("type") == "leg_kick"]      # the leg never swung
    assert ops.call(app, "match.kick")["code"] == "unavailable"                 # no kick out of a pause
    with app.lock:
        assert app._play_action("resume", {})["ok"]
    assert app.flow.phase == "free_kick" and app.flow.fk["stage"] == "walk" and app.flow.fk["id"] != kid


def test_app_kick_requests_and_aborts_on_the_link():
    """Robot source: the request repeats while the flow asks; a dropped request is aborted until the ack says over."""
    from fc.app import KICK_ABORT_S, App
    import tempfile
    from pathlib import Path
    d = Path(tempfile.mkdtemp())
    app = App("sim", runs_root=d / "runs", presets_dir=d / "presets")
    sim, app.sim = app.sim, None                                                # act as the robot source
    try:
        ack = {}
        app._lstat = {"blue": {"extra": ack}}
        app.kick_want = {"blue": {"id": "k1", "side": "right"}}
        assert app._kick_tick(10.0) == {"blue": {"id": "k1", "side": "right"}}
        assert app._kick_tick(10.1) == {"blue": {"id": "k1", "side": "right"}}
        ack["kick"] = {"id": "k1", "phase": "playing"}
        app.kick_want = {}
        assert app._kick_tick(10.2) == {"blue": {"id": "k1", "abort": True}}
        assert app._kick_tick(10.3) == {"blue": {"id": "k1", "abort": True}}
        ack["kick"] = {"id": "k1", "phase": "aborted"}
        assert app._kick_tick(10.4) == {}
        app.kick_want = {"blue": {"id": "k2", "side": "left"}}                  # a kick that ends on its own
        app._kick_tick(11.0)
        ack["kick"] = {"id": "k2", "phase": "done"}
        app.kick_want = {}
        assert app._kick_tick(11.1) == {}
        app.kick_want = {"blue": {"id": "k3", "side": "left"}}                  # no ack ever: abort, KICK_ABORT_S max
        app._kick_tick(12.0)
        app.kick_want = {}
        assert app._kick_tick(12.1) == {"blue": {"id": "k3", "abort": True}}
        assert app._kick_tick(12.1 + KICK_ABORT_S + 0.1) == {}
        # a short link gap in the kick stage: the link gate skips _decide (no kick_want), but the flow still asks,
        # so the request goes on and no abort is sent (review Dec 3: the abort would land when the link is back)
        f = MatchFlow([BLUE, RED], F, 0.0, free_kick="blue", rng=random.Random(3), params=P)
        f.fk["stage"] = "kick"
        app.flow, app.kick_want = f, {}
        assert app._kick_tick(13.0) == {"blue": {"id": f.fk["id"], "side": "right", "fire": True}}
        assert "blue" not in app._kick_abort
        app.flow = None
    finally:
        app.sim = sim
        app.close()

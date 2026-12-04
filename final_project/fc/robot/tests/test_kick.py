"""Leg kick on the bridge: packet "kick" key, ack block, KickPlay state machine, interlocks (pure, no ROS)."""
import hashlib
import json
import os
import sys

import pytest

ROBOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROBOT)
import drive_bridge as db  # noqa: E402

KEY = bytes(range(32))
K, W, LD = "neural_controller_student", "neural_controller_default", "neural_controller_liedown"
LEGS = ["neural_controller", W, LD, K]
REPO = os.path.abspath(os.path.join(ROBOT, "..", "..", ".."))


def pkt(seq=1, vx=0.0, vy=0.0, wz=0.0, **extra):
    m = {"v": 2, "robot": "blue", "sid": "s1", "seq": seq, "t": 1000.0 + seq * 0.01, "vx": vx, "vy": vy, "wz": wz}
    m.update(extra)
    return db.sign(KEY, m)


def standing(kick="inactive", walker="active"):
    return {W: walker, K: kick, LD: "inactive", "neural_controller": "inactive"}


def started(kp=None, t=0.0, side="right", kid="k1"):
    """A KickPlay whose switch to the kick controller was answered ok at t + 0.1 (now blending)."""
    kp = kp or db.KickPlay(K, W)
    acts = kp.request(t, kid, side, None)
    assert acts == [("switch_in", kp._token, [K], [W])] and kp.phase == "switching"
    assert kp.switch_answer(t + 0.1, acts[0][1], True) == [] and kp.phase == "blending"
    return kp


def played(t=0.0, side="right"):
    """Through the blend to the first clip publish (playing)."""
    kp = started(t=t, side=side)
    kp.on_clip(t + 1.0, "stand_idle")
    assert kp.step(t + 1.59, clip_subs=1) == []                     # blend 1.5 s from t + 0.1 not over yet
    assert kp.step(t + 1.6, clip_subs=1) == [("publish", "kick_" + side)] and kp.phase == "playing"
    return kp


# ---------------------------------------------------------------- packet parse

def test_kick_request_and_abort_parse():
    c = db.parse_packet(pkt(kick={"id": "a1b2c3d4", "side": "right"}), KEY)
    assert c.kick == ("a1b2c3d4", "right", False, True) and (c.vx, c.vy, c.wz) == (0.0, 0.0, 0.0)
    assert db.parse_packet(pkt(kick={"id": "a1", "abort": True}), KEY).kick == ("a1", None, True, False)
    assert db.parse_packet(pkt(kick={"id": "a1", "side": "left", "fire": False}), KEY).kick == ("a1", "left", False, False)
    assert db.parse_packet(pkt(), KEY).kick is None


@pytest.mark.parametrize("kick", [
    {"id": "a1", "side": "middle"}, {"id": "a1"}, {"id": "", "side": "left"}, {"id": "a b", "side": "left"},
    {"id": "x" * 33, "side": "left"}, {"id": 5, "side": "left"}, {"id": "a1", "abort": False},
    {"id": "a1", "abort": 1}, {"id": "a1", "side": "left", "abort": True}, {"id": "a1", "side": "left", "x": 1},
    {"id": "a1", "side": "left", "fire": 1}, {"id": "a1", "abort": True, "fire": True},
    "kick_right", None, [], True])
def test_malformed_kick_is_bad_kick(kick):
    with pytest.raises(db.PacketError) as err:
        db.parse_packet(pkt(kick=kick), KEY)
    assert err.value.reason == "bad_kick" and err.value.seq == 1


@pytest.mark.parametrize("motion", [{"vx": 0.1}, {"vy": -0.05}, {"wz": 0.2}])
def test_kick_with_motion_is_bad_kick(motion):
    with pytest.raises(db.PacketError, match="bad_kick"):
        db.parse_packet(pkt(kick={"id": "a1", "side": "left"}, **motion), KEY)


def test_estop_wins_over_kick():
    c = db.parse_packet(pkt(kick={"id": "a1", "side": "left"}, estop=True), KEY)
    assert c.estop and c.kick is None


def test_core_keeps_newest_kick_request_and_still_time():
    core = db.BridgeCore(KEY, "blue")
    assert core.on_packet(pkt(seq=1, vx=0.2), 0.0)[0]
    assert core.still_for(0.1) < 0                                   # motion command still fresh
    assert core.on_packet(pkt(seq=2), 0.1)[0]                         # zero before the ttl: still from now
    assert core.still_for(0.1) == 0.0 and core.still_for(0.4) == pytest.approx(0.3)
    assert core.on_packet(pkt(seq=3, vx=0.2), 1.0)[0]
    assert core.on_packet(pkt(seq=4, kick={"id": "k1", "side": "right"}), 1.5)[0]
    assert core.still_for(1.5) == pytest.approx(0.25)                 # the motion ended at its ttl (1.25)
    assert core.take_kick() == ("k1", "right", False, True) and core.take_kick() is None
    assert core.tick(1.55) == (0.0, 0.0, 0.0)                         # the kick packet carries zero motion
    assert db.BridgeCore(KEY, "blue").still_for(0.0) == float("inf")   # never asked to move


def test_estopped_core_drops_kick_requests():
    core = db.BridgeCore(KEY, "blue")
    core.trip("link")
    assert core.on_packet(pkt(seq=1, kick={"id": "k1", "side": "right"}), 0.0)[0]
    assert core.take_kick() == ("k1", "right", False, True)    # stored; the refusal says e-stopped (below)
    assert db.kick_refusal(K, W, LEGS, standing(), 0.1, core.estopped, False, None, False, 9.0, 0.0) == "e-stopped"


def test_ack_kick_block_and_kick_ctl():
    core = db.BridgeCore(KEY, "blue")
    core.on_packet(pkt(seq=1), 0.0)
    plain = json.loads(core.make_ack(1, "stock", None, core.snapshot(0.0)))
    assert "kick" not in plain                                       # no id seen: key absent (old shape)
    kp = db.KickPlay(K, W)
    kp.request(10.0, "k1", "left", "parked")
    ack = json.loads(core.make_ack(1, "stock", None, {**core.snapshot(0.0), "kick_ctl": K}, kick=kp.status(10.25)))
    assert db.verify(KEY, ack) and ack["bridge"]["kick_ctl"] == K
    assert ack["kick"] == {"id": "k1", "side": "left", "phase": "refused", "ok": False, "why": "parked", "ms": 250}


# ---------------------------------------------------------------- preconditions

def refusal(**kw):
    a = dict(kick_ctl=K, walker=W, legs=LEGS, states=standing(), states_age=0.2, estopped=False, parked=False,
             hold=None, imu_lie_active=False, still_s=1.0, wz=0.0, switch_ready=True)
    a.update(kw)
    return db.kick_refusal(**a)


def test_refusal_ok_when_all_preconditions_hold():
    assert refusal() is None and refusal(wz=None) is None


@pytest.mark.parametrize("kw,why", [
    ({"kick_ctl": None}, "no kick controller"), ({"estopped": True}, "e-stopped"), ({"parked": True}, "parked"),
    ({"hold": "imu_stall"}, "hold imu_stall"), ({"hold": "mux_unseen"}, "hold mux_unseen"),
    ({"imu_lie_active": True}, "IMU lie-down"), ({"switch_ready": False}, "not discovered"),
    ({"states": None}, "older than"), ({"states_age": None}, "older than"), ({"states_age": 1.2}, "older than"),
    ({"states": {W: "active"}}, "not loaded"), ({"states": standing(kick="active")}, "is active"),
    ({"states": standing(walker="inactive")}, "none active"),
    ({"states": {**standing(), "neural_controller": "active"}}, "not the only"),
    ({"still_s": 0.29}, "motion commanded"), ({"still_s": -0.1}, "motion commanded"),
    ({"wz": 0.31}, "turning"), ({"wz": -0.5}, "turning")])
def test_refusal_reasons(kw, why):
    assert why in refusal(**kw)


def test_refused_request_never_switches_and_reports():
    kp = db.KickPlay(K, W)
    assert kp.request(0.0, "k1", "right", "parked") == []
    assert kp.status(0.0)["phase"] == "refused" and not kp.running
    assert db.KickPlay(None, W).request(0.0, "k1", "right", None) == []      # no controller: refused anyway
    assert db.KickPlay(K, W).request(0.0, "k1", "up", None) == []           # bad side: refused anyway


# ---------------------------------------------------------------- the normal kick

def test_full_kick_sequence_ends_done():
    kp = played(t=0.0, side="right")
    assert kp.active_legs() == [K]
    kp.on_clip(2.0, "kick_right")
    kp.on_clip(5.0, "stand_idle")
    assert kp.step(5.29) == [] and kp.phase == "playing"
    acts = kp.step(5.31)
    assert acts == [("list",)] and kp.phase == "returning" and kp.wants_list
    assert kp.on_states(5.31, standing(kick="active", walker="inactive"), asked=5.2) == []   # asked too early
    acts = kp.on_states(5.35, standing(kick="active", walker="inactive"), asked=5.31)
    assert acts == [("switch_out", kp._token, [W], [K])] and not kp.wants_list
    assert kp.switch_answer(5.4, acts[0][1], True) == [] and kp.active_legs() == [W]
    assert kp.step(5.4 + 4.19) == [] and kp.running                    # walker blend: still holding zero
    kp.step(5.4 + 4.2)
    st = kp.status(9.6)
    assert st["phase"] == "done" and st["ok"] is True and st["why"] is None and st["id"] == "k1"
    assert st["ms"] == 9600


def test_same_id_does_nothing_and_new_id_waits_for_the_running_kick():
    kp = started()
    assert kp.request(0.2, "k1", "right", None) == []                   # same id again: nothing
    assert kp.request(0.3, "k2", "left", None) == [] and kp.id == "k1"   # another id while running: not taken
    kp.stop(0.4, "e-stop (link)")
    assert kp.request(0.5, "k1", "right", None) == [] and kp.id == "k1"   # an old id never starts again
    assert kp.request(0.6, "k2", "left", None)[0][0] == "switch_in" and kp.id == "k2"


def test_clip_republished_once_when_status_does_not_show_it():
    kp = played()
    assert kp.step(1.6 + 1.49) == []
    assert kp.step(1.6 + 1.5) == [("publish", "kick_right")]
    assert kp.step(1.6 + 2.5) == []                                     # only once more
    kp.on_clip(3.5, "kick_right")
    kp.on_clip(6.5, "stand_idle")
    assert kp.step(6.81) == [("list",)] and kp._end == "done"


def test_clip_cap_returns_and_fails():
    kp = played()
    kp.on_clip(2.0, "kick_right")                                     # never back at stand_idle
    assert kp.step(1.6 + 4.99) == []
    assert kp.step(1.6 + 5.0) == [("list",)] and kp._end == "failed" and "did not end" in kp.why
    kp = played()
    assert kp.step(1.6 + 1.5) == [("publish", "kick_right")]           # republish, still nothing
    assert kp.step(1.6 + 5.0) == []                                     # the cap counts from the republish
    assert kp.step(1.6 + 1.5 + 5.0) == [("list",)] and "never started" in kp.why


def test_clip_after_the_republish_is_not_cut_short():
    """A lost first publish: the republish at +1.5 s plays after the stand_idle loop (<= 1 s) for 3 s, so it ends
    up to 5.5 s after the first publish. The cap must not switch back before that (review RS-4)."""
    kp = played()
    kp.step(1.6 + 1.5)                                                  # republish
    kp.on_clip(1.6 + 2.5, "kick_right")
    assert kp.step(1.6 + 5.2) == [] and kp.phase == "playing"
    kp.on_clip(1.6 + 5.5, "stand_idle")
    assert kp.step(1.6 + 5.5 + 0.31) == [("list",)] and kp._end == "done"


def test_wrong_side_clip_does_not_count():
    kp = played(side="left")
    kp.on_clip(2.0, "kick_right")
    kp.on_clip(2.5, "stand_idle")
    assert kp.step(3.0) == [] and kp.phase == "playing" and not kp._kick_seen


def test_blend_waits_for_clip_status_and_subscriber_then_gives_up():
    kp = started()
    assert kp.step(1.7, clip_subs=1) == []                              # no clip_status since the switch
    kp.on_clip(1.8, "stand_idle")
    assert kp.step(1.9, clip_subs=0) == []                              # no subscriber on the clip topic
    kp = started()
    kp.on_clip(-1.0, "stand_idle")                                     # status from before the switch: stale
    assert kp.step(3.59, clip_subs=1) == []
    assert kp.step(3.6, clip_subs=1) == [("list",)] and kp.phase == "returning" and kp._end == "failed"


# ---------------------------------------------------------------- switching in: refused / unanswered

def test_switch_in_refused_fails_without_any_change():
    kp = db.KickPlay(K, W)
    tok = kp.request(0.0, "k1", "right", None)[0][1]
    assert kp.switch_answer(0.1, tok + 1, True) == [] and kp.phase == "switching"   # stale token ignored
    assert kp.switch_answer(0.2, tok, False) == [] and kp.phase == "failed" and kp.active_legs() is None


def test_switch_in_unanswered_decides_from_a_fresh_list():
    for states, phase in ((standing(kick="active", walker="inactive"), "blending"),
                          (standing(), "failed"),
                          (standing(walker="inactive"), "aborted")):
        kp = db.KickPlay(K, W)
        kp.request(0.0, "k1", "right", None)
        assert kp.step(0.99) == []
        assert kp.step(1.0) == [("list",)] and kp.wants_list
        assert kp.on_states(1.05, states, asked=0.9) == [] and kp.phase == "switching"   # asked before: ignored
        kp.on_states(1.1, states, asked=1.0)
        assert kp.phase == phase, states


def test_switch_in_unanswered_and_no_list_is_r3():
    kp = db.KickPlay(K, W)
    kp.request(0.0, "k1", "right", None)
    kp.step(1.0)
    assert kp.step(2.99) == []
    assert kp.step(3.0) == [("r3", "kick_unknown")] and kp.phase == "failed"


# ---------------------------------------------------------------- switching back: refused -> retry -> R3

def test_switch_back_refused_twice_trips_r3():
    kp = played()
    kp.on_clip(2.0, "kick_right")
    kp.on_clip(5.0, "stand_idle")
    kp.step(5.31)
    tok = kp.on_states(5.35, standing(kick="active", walker="inactive"), asked=5.31)[0][1]
    assert kp.switch_answer(5.4, tok, False) == [("list",)]             # retry from a fresh list
    tok = kp.on_states(5.5, standing(kick="active", walker="inactive"), asked=5.4)[0][1]
    assert kp.switch_answer(5.6, tok, False) == [("r3", "kick_return")]
    assert kp.phase == "failed" and "R3" in kp.why


def test_switch_back_unanswered_retries_then_r3():
    kp = played()
    kp.on_clip(2.0, "kick_right")
    kp.on_clip(5.0, "stand_idle")
    kp.step(5.31)
    kp.on_states(5.35, standing(kick="active", walker="inactive"), asked=5.31)
    assert kp.step(6.36) == [("list",)]
    assert kp.step(8.37) == [("r3", "kick_return")]                    # no list either


def test_late_switch_back_seen_in_list_holds_for_the_walker_blend():
    kp = played()
    kp.on_clip(2.0, "kick_right")
    kp.on_clip(5.0, "stand_idle")
    kp.step(5.31)
    kp.on_states(5.35, standing(kick="active", walker="inactive"), asked=5.31)
    kp.step(6.36)                                                      # unanswered: fresh list
    assert kp.on_states(6.4, standing(), asked=6.36) == [] and kp.phase == "returning"
    kp.step(6.4 + 4.2)
    assert kp.phase == "done"


# ---------------------------------------------------------------- aborts and stops

def test_laptop_abort_while_playing_switches_back_and_ends_aborted():
    kp = played()
    assert kp.abort(2.0, "other") == []                                # another id: nothing
    assert kp.abort(2.0, "k1") == [("list",)] and kp.phase == "returning"
    assert kp.abort(2.1, "k1") == []                                   # already returning
    tok = kp.on_states(2.2, standing(kick="active", walker="inactive"), asked=2.0)[0][1]
    kp.switch_answer(2.3, tok, True)
    kp.step(2.3 + 4.2)
    st = kp.status(7.0)
    assert st["phase"] == "aborted" and st["ok"] is False and st["why"] == "laptop abort"


def test_abort_during_switching_waits_for_the_answer():
    kp = db.KickPlay(K, W)
    tok = kp.request(0.0, "k1", "right", None)[0][1]
    assert kp.abort(0.05, "k1") == [] and kp.phase == "switching"
    assert kp.switch_answer(0.1, tok, True) == [("list",)] and kp.phase == "returning" and kp._end == "aborted"
    kp = db.KickPlay(K, W)
    tok = kp.request(0.0, "k1", "right", None)[0][1]
    kp.abort(0.05, "k1")
    kp.switch_answer(0.1, tok, False)                                  # nothing changed
    assert kp.phase == "aborted" and kp.why == "laptop abort"


def test_estop_park_imu_lie_stop_never_switch_back():
    for kp in (started(), played()):
        kp.stop(3.0, "e-stop (link)")
        st = kp.status(3.0)
        assert st["phase"] == "aborted" and st["why"] == "e-stop (link)" and not kp.running
        assert kp.step(10.0) == [] and kp.on_states(10.0, standing(kick="active", walker="inactive"), 9.0) == []
        assert kp.switch_answer(10.0, kp._token, True) == []           # a late answer changes nothing
    kp = db.KickPlay(K, W)
    kp.stop(0.0, "x")                                                  # nothing running: no-op
    assert kp.status(0.0) is None


def test_r3_or_gamepad_x_seen_in_list_ends_aborted():
    kp = played()
    assert kp.on_states(2.0, standing(kick="active", walker="inactive"), asked=1.0) == []
    assert kp.on_states(2.0, standing(walker="inactive"), asked=1.0) == [] and kp.running   # asked before playing
    kp.on_states(2.1, standing(walker="inactive"), asked=2.0)
    assert kp.phase == "aborted" and "R3" in kp.why
    kp = started()
    kp.on_states(0.6, standing(), asked=0.5)
    assert kp.phase == "aborted" and "gamepad X" in kp.why


def test_imu_lie_switches_the_kick_controller_off():
    kp = played()
    assert db.walker_active(standing(), LEGS, LD)                       # stale cache: walker
    assert db.lie_switch_request(standing(), LEGS, LD, W, kp.active_legs()) == ([LD], [K])
    assert db.lie_switch_request(standing(), LEGS, LD, W, None) == ([LD], [W])       # unchanged without a kick
    assert db.walker_active(standing(kick="active", walker="inactive"), LEGS, LD)    # the kick counts as a walker


def test_r3_list_always_names_the_kick_controller():
    assert db.r3_deactivate_list(standing(), W, LEGS, K) == [W, K]
    assert db.r3_deactivate_list(None, W, LEGS, K) == [W, K]
    assert db.r3_deactivate_list(standing(kick="active", walker="inactive"), W, LEGS, K) == [K, W]
    assert db.r3_deactivate_list(standing(), W, LEGS) == [W]            # no kick configured: as before
    assert db.r3_deactivate_list(standing(), W, [W], K) == [W]          # only names from --legs


# ---------------------------------------------------------------- policy copy

def test_robot_policy_copy_is_byte_identical_to_the_trick_policy():
    a = os.path.join(ROBOT, "policies", "leg_kick.json")
    b = os.path.join(REPO, "gemini_pupper", "tricks", "operator", "leg_kick", "policy.json")
    if not os.path.exists(b):
        pytest.skip("gemini_pupper tree not in this checkout")
    da, db_ = open(a, "rb").read(), open(b, "rb").read()
    assert da == db_
    assert hashlib.sha256(da).hexdigest() == "9c841f2680d0747cb4fd484bd99218e2f661ac5e4257076f0a8027a76e22fc81"


# ---------------------------------------------------------------- armed (free kick: blend while the ball is placed)
def armed(t=0.0):
    """Switched in and blended with fire false: holding the kick pose."""
    kp = db.KickPlay(K, W)
    acts = kp.request(t, "a1", "right", None, fire=False)
    assert kp.switch_answer(t + 0.1, acts[0][1], True) == [] and kp.phase == "blending"
    kp.on_clip(t + 1.0, "stand_idle")
    kp.touch(t + 1.0, "a1", False)
    assert kp.step(t + 1.6, clip_subs=1) == [] and kp.phase == "armed" and kp.active_legs() == [K]
    return kp


def test_armed_holds_until_fire_then_plays_at_once():
    kp = armed()
    for i in range(1, 30):                                       # the laptop repeats the request: stays armed
        kp.touch(1.6 + 0.1 * i, "a1", False)
        assert kp.step(1.6 + 0.1 * i, clip_subs=1) == [] and kp.phase == "armed"
    assert kp.status(5.0)["phase"] == "armed" and kp.status(5.0)["ok"] is None
    assert kp.touch(5.0, "a1", True) == [("publish", "kick_right")] and kp.phase == "playing"   # KICK: no wait
    assert kp.touch(5.1, "a1", True) == []                       # repeats do nothing


def test_fire_during_the_blend_plays_when_the_blend_ends():
    kp = db.KickPlay(K, W)
    acts = kp.request(0.0, "a1", "right", None, fire=False)
    kp.switch_answer(0.1, acts[0][1], True)
    kp.on_clip(1.0, "stand_idle")
    assert kp.touch(1.2, "a1", True) == [] and kp.phase == "blending"
    assert kp.step(1.6, clip_subs=1) == [("publish", "kick_right")] and kp.phase == "playing"


def test_armed_returns_to_the_walker_when_the_laptop_goes_quiet():
    kp = armed()
    assert kp.step(1.0 + db.KICK_ARM_TTL_S - 0.01, clip_subs=1) == [] and kp.phase == "armed"
    assert kp.step(1.0 + db.KICK_ARM_TTL_S + 0.01, clip_subs=1) == [("list",)]
    assert kp.phase == "returning" and kp._end == "aborted" and "laptop" in kp.why


def test_armed_abort_stop_and_lost_controller():
    kp = armed()
    assert kp.abort(2.0, "a1") == [("list",)] and kp.phase == "returning" and kp._end == "aborted"
    kp = armed()
    kp.stop(2.0, "e-stop (link)")
    assert kp.phase == "aborted" and kp.touch(2.1, "a1", True) == []      # never plays after a stop
    kp = armed()
    kp.on_states(2.0, {K: "inactive", W: "inactive"}, asked=2.0)         # R3 took the legs
    assert kp.phase == "aborted"

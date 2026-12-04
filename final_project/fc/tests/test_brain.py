"""Brain unit tests: geometry, roles, safety, shaping. Run from final_project/: pytest fc/tests -q"""
import math

from fc.brain import DEFAULTS, TUNE, Brain, Coach, merged, seg_dist, shape, to_body, unit
from fc.core import Ball, Cmd, Field, Pose, RobotCfg, RobotObs, World, wrap

F = Field(length=2.63, width=1.93, goal_width=0.61, goal_depth=0.30, ball_radius=0.09, robot_radius=0.18)
WF = Field(length=3.36, width=2.70, goal_width=1.22, goal_depth=0.30, ball_radius=0.089, robot_radius=0.18)
BLUE = RobotCfg("blue", "blue", 10, "", "stock")
RED = RobotCfg("red", "red", 11, "", "stock")
P = merged({"fast_yaw_bias_deg": 0.0})   # base speeds; no fast-gait heading correction (geometry tests)
TASK = {"coach_task": "attack"}         # a Coach task: the vs-human features are off


def world(t, me=None, ball=(0.0, 0.0), other=None, me_t=None):
    robots = {}
    if me is not None:
        robots["blue"] = RobotObs("blue", Pose(*me), t if me_t is None else me_t)
    if other is not None:
        robots["red"] = RobotObs("red", Pose(*other), t)
    b = None if ball is None else Ball(ball[0], ball[1], 0.0, 0.0, t)
    return World(t, b, robots)


def run(brain, w_fn, n, params=P, dt=1 / 30):
    out = []
    for i in range(n):
        out.append(brain.decide(w_fn(i * dt), params))
    return out


def test_settings_are_few_and_everything_else_is_fixed_tuning():
    assert len(DEFAULTS) <= 36 and not set(DEFAULTS) & set(TUNE)   # 36: gk_commit (Dec 3)
    assert merged({"max_vx": 0.9})["max_vx"] == 0.9 and merged({})["dribble_close"] == 0.55


def test_geometry_helpers():
    assert abs(seg_dist((0, 0), (1, 0), (0.5, 0.3)) - 0.3) < 1e-9
    assert abs(seg_dist((0, 0), (1, 0), (2, 0)) - 1.0) < 1e-9
    assert unit(3, 4) == (0.6, 0.8)
    bx, by = to_body(Pose(0, 0, math.pi / 2), 0.0, 1.0)  # world +y is body forward when facing north
    assert abs(bx - 1) < 1e-9 and abs(by) < 1e-9


def test_frame_behind_ball_and_goal_sides():
    b = Brain(BLUE, F)
    assert b.att_x > 0 and b.own_x < 0
    u, n, a, l, phi = b._frame(Pose(-0.5, 0.0, 0.0), (0.0, 0.0), P)
    assert u[0] > 0.99 and a < 0 and abs(l) < 1e-6 and abs(abs(phi) - math.pi) < 1e-6
    r = Brain(RED, F)
    u, *_ = r._frame(Pose(0.5, 0, math.pi), (0.0, 0.0), P)
    assert u[0] < -0.99


def test_wall_ball_push_direction_keeps_stage_inside_field():
    b = Brain(BLUE, F)
    B = (0.0, -F.width / 2 + F.ball_radius)  # ball touching the south wall
    u, *_ = b._frame(Pose(-0.5, -0.5, 0.0), B, P)
    c = F.ball_radius + F.robot_radius + 0.03
    assert B[1] - u[1] * c >= -F.width / 2 + P["field_margin"] - 1e-6


def test_clear_push_walks_through_ball():
    b = Brain(BLUE, F)
    for i in range(10):
        cmd, dbg = b._clear_push(Pose(-0.30, 0.0, 0.0), (0.0, 0.0), [], P, i / 30)
    assert dbg["phase"] == "push" and cmd.vx > 0.25 and abs(cmd.wz) < 0.1
    assert dbg["target"][0] > 0.0  # aim point is beyond the ball, toward the east goal


def test_clear_push_squares_up_and_backs_off_before_pushing():
    b = Brain(BLUE, F)
    cmd, dbg = b._clear_push(Pose(-0.40, 0.0, math.pi / 2), (0.0, 0.0), [], P, 0.0)
    assert dbg["phase"] == "square" and cmd.vx == 0.0 and cmd.wz < -0.3  # turn right toward +x, no walking
    # body within clearance and the ball ahead of it: step back while turning
    cmd, dbg = Brain(BLUE, F)._clear_push(Pose(-0.26, 0.0, math.radians(60)), (0.0, 0.0), [], P, 0.0)
    assert dbg["phase"] == "square" and cmd.vx < 0.0 and cmd.wz < 0.0
    # within push_max_heading_deg: push
    cmd, dbg = Brain(BLUE, F)._clear_push(Pose(-0.30, 0.0, math.radians(30)), (0.0, 0.0), [], P, 0.0)
    assert dbg["phase"] == "push"


def test_wrong_side_routes_around_with_clearance():
    b = Brain(BLUE, F)
    cmd, dbg = b._clear_push(Pose(0.40, 0.0, math.pi), (0.0, 0.0), [], P, 0.0)
    assert dbg["phase"] == "route"
    tx, ty = dbg["target"]
    clear = F.ball_radius + F.robot_radius + P["clear_margin"]
    assert math.hypot(tx, ty) >= clear  # waypoint is outside the ball clearance circle
    assert seg_dist((0.40, 0.0), (tx, ty), (0.0, 0.0)) > F.robot_radius
    _, dbg = Brain(BLUE, F).decide(world(0.0, (0.40, 0.0, math.pi), (0.0, 0.0)), P)
    assert dbg["role"] == "attack" and dbg["phase"] == "dr_route"   # the dribble attack orbits the same way


def test_stale_pose_stops():
    b = Brain(BLUE, F)
    v0 = run(b, lambda t: world(t, (-0.3, 0.0, 0.0)), 30)[-1][0].vx
    assert v0 > 0.1
    # vs a human the robot keeps going on its dead-reckoned pose up to occl_pose_s; with a Coach task to pose_stale_s.
    # A lost tag is an ordinary stop: it ramps down at decel (no new turn), never steps to zero
    t0 = 2.0
    cmd, dbg = b.decide(world(t0, (-0.3, 0.0, 0.0), me_t=t0 - P["occl_pose_s"] - 0.05), P)
    assert cmd.tag == "pose_stale" and dbg["role"] == "idle" and dbg["phase"] == "pose_stale"
    assert 0.0 < cmd.vx < v0 and cmd.wz == 0.0
    for i in range(1, 40):
        cmd, _ = b.decide(world(t0 + i / 30, (-0.3, 0.0, 0.0), me_t=t0 - P["occl_pose_s"] - 0.05), P)
    assert (cmd.vx, cmd.vy, cmd.wz) == (0.0, 0.0, 0.0)
    cmd, dbg = Brain(BLUE, F).decide(world(2.0, (-0.3, 0.0, 0.0), me_t=2.0 - P["pose_stale_s"] - 0.05), {**P, **TASK})
    assert cmd == Cmd.stop("pose_stale")   # (standing still: zero at once)
    cmd, dbg = b.decide(World(t0 + 2.0, Ball(0, 0, t=t0 + 2.0), {}), P)  # robot missing entirely
    assert (cmd.vx, cmd.vy, cmd.wz) == (0.0, 0.0, 0.0) and dbg["phase"] == "pose_stale"


def test_ball_lost_holds_still():
    s = Brain(BLUE, F)   # never seen a ball: stand still
    res = run(s, lambda t: world(t, (-0.6, 0.0, 0.0), ball=None), 30)
    assert res[-1][1]["phase"] == "ball_lost_hold" and abs(res[-1][0].vx) < 1e-9
    b = Brain(BLUE, F)   # with a Coach task a lost ball is a stop (vs a human: guard the goal centre, below)
    run(b, lambda t: world(t, (-0.6, 0.0, 0.0)), 30, {**P, **TASK})
    res = run(b, lambda t: world(1.0 + t, (-0.6, 0.0, 0.0), ball=None), 60, {**P, **TASK})
    assert res[-1][1]["phase"] == "ball_lost_hold" and abs(res[-1][0].vx) < 1e-9


def test_clamps_and_rate_limits():
    q = {**P, "max_vx": 0.1, "max_wz": 0.4}
    b = Brain(BLUE, F)
    res = run(b, lambda t: world(t, (-0.8, 0.5, 2.5), (0.3, -0.4)), 90, q)
    prev = Cmd()
    for cmd, _ in res:
        assert abs(cmd.vx) <= 0.1 + 1e-9 and abs(cmd.wz) <= 0.4 + 1e-9 and abs(cmd.vy) <= q["max_vy"] + 1e-9
        assert abs(cmd.vx - prev.vx) <= q["accel_vx"] / 30 + 1e-9
        assert abs(cmd.wz - prev.wz) <= max(q["accel_wz"] / 30, TUNE["wz_min"]) + 1e-9  # (heading-hold step)
        prev = cmd


def test_auto_one_robot_means_attack():
    b = Brain(BLUE, F)
    _, dbg = b.decide(world(0.0, (-1.0, 0.0, math.pi), (0.5, 0.5)), P)
    assert dbg["role"] == "attack"


def test_defend_goalie_line_and_mouth_clamp():
    b = Brain(BLUE, F)
    q = {**P, "role_mode": "defend"}
    gx = -F.length / 2 + q["goalie_dist"]
    for cmd, d in run(b, lambda t: world(t, (gx, 0.0, math.pi / 2), (gx + 0.5, 0.9)), 10, q):
        assert d["role"] == "defend" and d["phase"] == "guard"
        assert abs(d["target"][0] - gx) < 1e-6 and abs(d["target"][1]) <= F.goal_width / 2 - q["gk_edge_m"] + 1e-6
    assert cmd.vx > 0  # sideways body faces north: moving north toward the ball's side is forward walking


def test_defend_clears_ball_in_front_of_goal():
    b = Brain(BLUE, F)
    q = {**P, "role_mode": "defend"}
    _, d = b.decide(world(0.0, (-1.0, 0.0, 0.0), (-0.95, 0.1)), q)
    assert d["phase"].startswith("clear_")


def test_defend_does_not_clear_a_crossing_ball_or_one_on_the_goal_line():
    q = {**P, "role_mode": "defend", "max_vx": 0.8, "max_wz": 1.2}
    gx = -WF.length / 2 + q["goalie_dist"]

    def phase(ball, v=(0.0, 0.0)):
        b = Brain(BLUE, WF)
        w = World(0.0, Ball(ball[0], ball[1], v[0], v[1], 0.0), {"blue": RobotObs("blue", Pose(gx, 0.0, math.pi / 2), 0.0)})
        return b.decide(w, q)[1]["phase"]

    L = WF.length / 2
    assert phase((-L + 0.4, 0.2)).startswith("clear_")                 # slow ball in the clear zone: cleared
    assert phase((-L + 0.4, 0.2), (0.0, 0.2)).startswith("clear_")
    assert not phase((-L + 0.4, 0.2), (0.0, 0.4)).startswith("clear_")  # crossing the mouth: guard
    assert not phase((-L + 0.05, 0.5)).startswith("clear_")             # on the line by the post (Nov 29): guard


def test_opponent_repulsion_steers_away():
    b = Brain(BLUE, F)
    rx, ry = b._repel(Pose(0, 0, 0), [Pose(0.3, 0.0, 0.0)], P)
    assert rx < 0  # pushed away from an opponent ahead


def test_shape_rate_limits_and_ramps_stops():
    q = {**P, "accel_vx": 0.6, "accel_wz": 2.0, "max_vx": 0.3}
    c = shape(Cmd(1.0, 0.0, 1.0, "go"), Cmd(), 0.1, q)
    assert abs(c.vx - 0.06) < 1e-9 and abs(c.wz - 0.2) < 1e-9 and c.tag == "go"
    c = shape(Cmd(1.0, 0.0, 0.0), Cmd(0.29, 0.0, 0.0), 1.0, q)
    assert abs(c.vx - 0.3) < 1e-9  # clamped to max_vx
    c = shape(Cmd.stop("stale"), Cmd(0.3, 0.1, 0.8), 1 / 30, q)   # a stop ramps like any speed change
    assert c.tag == "stale" and abs(c.vx - (0.3 - 0.6 / 30)) < 1e-9 and abs(c.wz - (0.8 - 2.0 / 30)) < 1e-9
    assert shape(Cmd.stop(), Cmd(), 1 / 30, q) == Cmd.stop()        # standing still: stays zero
    assert shape(Cmd(0.2, 0, 0), Cmd(), 0.1, {}).vx > 0  # missing keys fall back to DEFAULTS
    assert abs(shape(Cmd(-1.0, 0, 0), Cmd(-0.29, 0, 0), 1.0, {**q, "max_vx": 1.0}).vx + TUNE["max_vx_back"]) < 1e-9


def test_sent_resets_the_ramp():
    b = Brain(BLUE, F)
    run(b, lambda t: world(t, (-0.6, 0.0, 0.0), (0.0, 0.0)), 60)
    assert b.out.vx > 0.2
    b.sent(Cmd.stop("stale"))
    cmd, _ = b.decide(world(2.1, (-0.6, 0.0, 0.0), (0.0, 0.0)), P)
    assert cmd.vx <= P["accel_vx"] * 0.25 + 1e-9  # ramps up from the stop, no step back to speed


def test_orbit_side_is_held_near_wall():
    b = Brain(BLUE, F)
    B = (0.3, F.width / 2 - 0.25)  # ball near the north wall, robot in front of it (wrong side)
    sides = set()
    for i in range(45):  # 1.5 s < orbit_hold_s: no flip-flop even when the waypoint grazes the margin
        t = i / 30
        b.decide(world(t, (0.62, B[1] + 0.02 * (-1) ** i, math.pi), B), P)
        sides.add(b.orbit_side)
    assert len(sides) == 1


def test_route_waypoint_clamped_inside_the_fence_margin():
    b = Brain(BLUE, F)
    B = (0.2, F.width / 2 - 0.12)
    _, d = b.decide(world(0.0, (0.5, F.width / 2 - 0.2, math.pi), B), P)
    assert d["phase"] == "dr_route"
    assert abs(d["target"][1]) <= F.width / 2 - P["wall_margin_m"] + 1e-6


def test_goto_mode_reaches_then_turns_then_stops():
    b = Brain(BLUE, F)
    q = {**P, "role_mode": "goto", "goto_x": 0.5, "goto_y": 0.2, "goto_yaw": math.pi / 2}
    cmd, d = b.decide(world(0.0, (0.0, 0.0, 0.0), ball=None), q)  # works without a ball
    assert d["role"] == "goto" and d["phase"] == "goto" and not d["done"] and cmd.vx > 0
    _, d = b.decide(world(0.1, (0.5, 0.2, 0.0), ball=None), q)
    assert d["phase"] == "goto_turn"
    cmd, d = b.decide(world(0.2, (0.5, 0.21, math.pi / 2), ball=None), q)
    assert d["done"] and cmd.vx == 0.0 and cmd.vy == 0.0 and abs(cmd.wz) <= 0.1 + 1e-9  # a brain stop ramps
    _, d = b.decide(world(0.3, (0.5, 0.21, 0.0), ball=None), {**q, "goto_yaw": None})
    assert d["done"]  # no heading requested


FAST = {**P, "max_vx": 0.75, "max_wz": 2.0, "accel_vx": 1.2, "decel_vx": 2.0}


def test_fast_mode_skips_the_gait_band_and_cruises():
    b = Brain(BLUE, F)
    q = {**FAST, "role_mode": "goto", "goto_x": 1.1, "goto_y": 0.0}
    res = run(b, lambda t: world(t, (-1.1, 0.0, 0.0), ball=None), 60, q)
    vxs = [c.vx for c, _ in res]
    assert not [v for v in vxs if 0.45 + 1e-9 < v < 0.6 - 1e-9]  # stepped across, never inside
    assert max(vxs) > 0.74
    # a want hovering inside the band holds the side it is on
    c = Brain(BLUE, F)
    c.fast = False
    assert c._gait(Cmd(0.55, 0, 0), 0.0, FAST).vx == 0.45
    c.fast = True
    assert c._gait(Cmd(0.55, 0, 0), 0.0, FAST).vx == 0.6
    assert c._gait(Cmd(0.5, 0, 0), 0.0, FAST).vx == 0.45 and not c.fast  # below the middle: down-shift
    assert c._gait(Cmd(0.7, 0, 0), 0.1, FAST).vx == 0.45  # up-shift waits gait_hold_s
    assert c._gait(Cmd(0.7, 0, 0), 0.7, FAST).vx == 0.7


GAIT = {**FAST, "gait_up_s": 1.5, "gait_min_fast_s": 1.5}


def test_gait_commitment_upshifts_late_and_holds_a_fast_stint():
    """The walker hard-switches trot -> fast at vx 0.5: up-shift only after wanting fast gait_up_s, then stay fast
    gait_min_fast_s through dips (the turn gives way); a real slow-down still passes and is counted."""
    c = Brain(BLUE, F)
    assert c._gait(Cmd(0.7, 0, 0), 0.0, GAIT).vx == 0.45          # wanting fast: still trotting
    assert c._gait(Cmd(0.7, 0, 0), 1.0, GAIT).vx == 0.45
    assert c._gait(Cmd(0.4, 0, 0), 1.2, GAIT).vx == 0.4           # a dip restarts the wait
    assert c._gait(Cmd(0.7, 0, 0), 1.3, GAIT).vx == 0.45
    assert c._gait(Cmd(0.7, 0, 0), 2.7, GAIT).vx == 0.45 and not c.fast
    assert c._gait(Cmd(0.7, 0, 0), 2.85, GAIT).vx == 0.7 and c.fast  # wanted fast 1.5 s: up-shift
    held = c._gait(Cmd(0.3, 0, 2.0), 3.5, GAIT)                    # a dip inside the stint: held fast
    assert held.vx == 0.6 and c.fast and c.gait_note == "held"
    assert abs(held.wz - GAIT["max_alat"] / 0.6) < 1e-9            # ... and the turn gives way (|vx wz| <= max_alat)
    assert c._gait(Cmd(0.3, 0, 0), 4.4, GAIT).vx == 0.3 and not c.fast and c.gait_note is None  # stint over
    assert c.gait_forced == 0
    # real slow-downs inside a stint pass at once and are counted: a stop, and a flagged slow-down (guard, ball close)
    for want, slow in ((Cmd(0.0, 0, 1.0), False), (Cmd(0.3, 0, 0), True)):
        c = Brain(BLUE, F)
        c.fast, c.fast_t = True, 0.0
        c.slow = slow
        assert c._gait(want, 0.5, GAIT).vx == want.vx and not c.fast and c.gait_note == "forced" and c.gait_forced == 1
    # off (0): today's behaviour, an immediate down-shift
    c = Brain(BLUE, F)
    c.fast, c.fast_t = True, 0.0
    assert c._gait(Cmd(0.3, 0, 0), 0.1, FAST).vx == 0.3 and not c.fast and c.gait_note is None


GATE = {**FAST, "fast_gate_deg": 15.0}


def test_fast_gate_upshifts_only_into_a_clean_straight_run():
    """fast_gate_deg on: the up-shift waits for a straight open run (aim within 15 deg, |wz| <= gate_wz, >= 1 m to
    run, ball >= 0.6 m unless carried straight at the goal, no fence 0.4 m ahead, no robot 0.6 m); once fast it
    stays fast (commitment); off = today."""
    c = Brain(BLUE, F)
    c.gate_why = None
    assert c._gait(Cmd(0.7, 0, 0.6), 0.0, GATE).vx == 0.45 and c.gait_note == "gated" and c.gate_why == "turn"
    assert not c.fast
    for why in ("ball", "fence", "heading", "short", "robot", "nodata"):
        c.gate_why = why
        assert c._gait(Cmd(0.7, 0, 0), 0.0, GATE).vx == 0.45 and c.gait_note == "gated" and not c.fast
    c.gate_why = None
    assert c._gait(Cmd(0.7, 0, 0.2), 0.0, GATE).vx == 0.7 and c.fast and c.gait_note is None  # clean: up-shift
    c.gate_why = "ball"   # already fast: the gate never drops it
    assert c._gait(Cmd(0.7, 0, 0.6), 0.1, GATE).vx == 0.7 and c.fast
    off = Brain(BLUE, F)  # off: blocked reasons are ignored, today's up-shift
    off.gate_why = "ball"
    assert off._gait(Cmd(0.7, 0, 0.6), 0.0, FAST).vx == 0.7 and off.fast and off.gait_note is None
    # the reasons, from the geometry (F: 2.63 x 1.93, blue attacks +x)
    b = Brain(BLUE, F)

    def why(pose, tgt, others=(), carry=None, ball=None, intercept=None):
        dbg = {"target": list(tgt)}
        if intercept:
            dbg["intercept"] = list(intercept)
        b._fast_gate(Pose(*pose), dbg, carry, [Pose(*o) for o in others], GATE, ball)
        return b.gate_why

    assert why((-1.0, 0.0, 0.0), (1.0, 0.0)) is None                     # straight open run
    assert why((-1.0, 0.0, 0.0), (1.0, 0.8)) == "heading"                # aim 22 deg off the nose
    assert why((-1.0, 0.0, 0.0), (-0.3, 0.0)) == "short"                 # 0.7 m to run
    assert why((-1.0, 0.0, 0.0), (1.0, 0.0), ball=(-0.6, 0.1)) == "ball"  # the ball close (defending)
    assert why((0.0, 0.5, math.pi / 2), (0.0, 2.0)) == "fence"          # 0.29 m of floor ahead of the body
    assert why((-1.0, 0.0, 0.0), (1.0, 0.0), others=[(-0.5, 0.2, 0.0)]) == "robot"
    # attack: the run ends at the meeting point; carrying the ball straight at the goal is a long clean run
    assert why((-0.5, 0.0, 0.0), (0.2, 0.0), carry=(0.2, 0.0), intercept=(0.2, 0.0)) == "short"  # 0.7 m to it
    assert why((-1.0, 0.0, 0.0), (-0.6, 0.0), carry=(-0.75, 0.0), intercept=(-0.75, 0.0)) is None
    B = (-1.0 + 0.25 * math.cos(0.5), 0.25 * math.sin(0.5))   # carried on the nose, but the goal 29 deg off it
    assert why((-1.0, 0.0, 0.5), (-0.6, 0.2), carry=B, intercept=B) == "ball"
    off_b = Brain(BLUE, F)
    off_b._fast_gate(Pose(-1.0, 0.0, 0.0), {"target": [1.0, 0.8]}, None, [], FAST)
    assert off_b.gate_why is None


def test_fast_gate_in_a_walk():
    """goto walk at 0.75, gate on: facing the target it still reaches the fast gait; held 17 deg off it (an arc) it
    trots (dbg gait "gated", heading) and never commands inside the band; off, the same arc up-shifts (today)."""
    q = {**GATE, "role_mode": "goto", "goto_x": 1.2, "goto_y": 0.0}
    res = run(Brain(BLUE, WF), lambda t: world(t, (-1.4, 0.0, 0.0), ball=None), 45, q)
    assert max(c.vx for c, _ in res) > 0.7
    res = run(Brain(BLUE, WF), lambda t: world(t, (-1.4, 0.0, 0.3), ball=None), 45, q)
    vxs = [c.vx for c, _ in res]
    assert not [v for v in vxs if 0.45 + 1e-9 < v < 0.6 - 1e-9] and max(vxs) <= 0.45
    assert res[-1][1].get("gait") == "gated" and res[-1][1].get("gate") == "heading"
    res = run(Brain(BLUE, WF), lambda t: world(t, (-1.4, 0.0, 0.3), ball=None), 45, {**q, "fast_gate_deg": 0.0})
    assert max(c.vx for c, _ in res) >= 0.6 and not any(d.get("gait") == "gated" for _, d in res)


def test_gait_commitment_in_a_walk_and_guards_still_slow():
    """goto walk at 0.75 with commitment on: trots gait_up_s before the fast gait, never inside the band; a fence
    guard's slow-down marks the want as a real slow-down."""
    b = Brain(BLUE, WF)
    q = {**GAIT, "role_mode": "goto", "goto_x": 1.2, "goto_y": 0.0}
    res = run(b, lambda t: world(t, (-1.4, 0.0, 0.0), ball=None), 75, q)
    vxs = [c.vx for c, _ in res]
    assert not [v for v in vxs if 0.45 + 1e-9 < v < 0.6 - 1e-9]
    first_fast = next(i for i, v in enumerate(vxs) if v >= 0.6)
    assert first_fast / 30 >= GAIT["gait_up_s"] - 0.05 and max(vxs) > 0.7
    b = Brain(BLUE, WF)
    b._guards(Pose(0.0, WF.width / 2 - 0.25, math.pi / 2), Cmd(0.75, 0, 0), {}, World(0.0, None, {}), 0.0, q)
    assert b.slow   # walking at the fence: capped, a real slow-down


HDB = {**FAST, "goto_db_deg": 6.0}


def test_heading_deadband_has_hysteresis_and_a_wz_floor():
    """The robot's heading hold replaces a walking |wz| < 0.1 with its own: below goto_db_deg send exactly 0, turn
    again only above twice it, and then with |wz| >= wz_floor."""
    b = Brain(BLUE, F)
    d = math.radians
    assert b._head_db(d(10), 0.17, HDB) == 0.0                       # inside 2 x 6 deg, not turning: IMU hold steers
    assert b._head_db(d(13), 0.05, HDB) == TUNE["wz_floor"]          # above 12 deg: turn, never below the floor
    assert b._head_db(d(8), 0.14, HDB) == TUNE["wz_floor"]           # turning: keeps turning down to 6 deg
    assert b._head_db(d(-8), -0.3, HDB) == -0.3
    assert b._head_db(d(5), 0.09, HDB) == 0.0                        # below 6 deg: let go
    assert b._head_db(d(10), 0.17, HDB) == 0.0                       # ... and stays off until 12 deg
    assert b._head_db(d(90), 1.5, HDB) == 1.5                        # a real turn always turns
    assert Brain(BLUE, F)._head_db(d(3), 0.05, FAST) == 0.05         # off (0): unchanged
    # shape with the deadband on: no wz in (0, wz_floor), ramps up and down included
    for start, want in ((Cmd(0, 0, 0), Cmd(0.3, 0, 0.12)), (Cmd(0.3, 0, 1.0), Cmd(0.3, 0, 0)),
                        (Cmd(0.3, 0, 0.4), Cmd(0.3, 0, -0.4))):
        seq = _shaped(HDB, start, [want] * 40)
        assert not [c.wz for c in seq if 0.0 < abs(c.wz) < TUNE["wz_floor"] - 1e-9]
        assert abs(seq[-1].wz - want.wz) < 1e-9 or (abs(want.wz) < TUNE["wz_floor"] and seq[-1].wz == TUNE["wz_floor"])


def test_heading_deadband_in_a_walk_reaches_the_target():
    """goto with the deadband on (pose integrated from the commands): arrives, and never sends a wz the robot's heading
    hold would swallow."""
    b = Brain(BLUE, WF)
    q = {**HDB, "role_mode": "goto", "goto_x": 0.8, "goto_y": 0.5, "max_vx": 0.4}
    x, y, yaw, dt = -0.8, -0.3, 0.3, 1 / 30
    wzs = []
    for i in range(300):
        cmd, dbg = b.decide(world(i * dt, (x, y, yaw), ball=None), q)
        wzs.append(cmd.wz)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = x + (c * cmd.vx - s * cmd.vy) * dt, y + (s * cmd.vx + c * cmd.vy) * dt
        yaw += cmd.wz * dt
    assert math.hypot(x - 0.8, y - 0.5) < 2 * q["goto_tol_m"]
    assert not [w for w in wzs if 0.0 < abs(w) < TUNE["wz_floor"] - 1e-9]
    assert sum(w == 0.0 for w in wzs) > 0.2 * len(wzs)   # the IMU hold steers a good share of the walk


YLP = {**P, "yaw_tau_s": 0.25}


def test_steering_yaw_low_pass_smooths_tag_noise_without_lagging_a_commanded_turn():
    import statistics
    dt = 1 / 30
    noise = [0.12 * math.sin(2.3 * i) * (1 if i % 3 else -1) for i in range(120)]   # ~5 deg std, frame jumps
    for base in (0.3, math.pi - 0.02):                                             # also across the +-pi seam
        b = Brain(BLUE, F)
        out = [b._steer_yaw(wrap(base + n), i * dt, YLP) for i, n in enumerate(noise)][30:]
        err = [wrap(y - base) for y in out]
        assert statistics.pstdev(err) < 0.35 * statistics.pstdev(noise) and abs(statistics.mean(err)) < 0.02
    # a commanded turn (1 rad/s, executing after act_lag_s): followed without the 0.25 rad lag of a plain low-pass
    b = Brain(BLUE, F)
    for i in range(60):
        t = i * dt
        b.hist.append((t, 0.0, 0.0, 1.0))
        y = b._steer_yaw(wrap(max(0.0, t - YLP["act_lag_s"])), t, YLP)
    assert abs(wrap(y - (t - YLP["act_lag_s"]))) < 0.03
    # off: the raw yaw; a gap restarts it on the raw yaw
    assert Brain(BLUE, F)._steer_yaw(1.0, 0.0, P) == 1.0
    assert b._steer_yaw(2.0, 60.0, YLP) == 2.0


def test_steering_yaw_low_pass_leaves_positions_alone():
    q = {**YLP, "role_mode": "goto", "goto_x": 0.8, "goto_y": 0.0}
    res = {}
    for name, params in (("raw", {**q, "yaw_tau_s": 0.0}), ("lp", q)):
        b = Brain(BLUE, F)
        res[name] = [b.decide(world(i / 30, (-0.5, 0.0, 0.1 * (-1) ** i), ball=None), params)[1]["pose"]
                     for i in range(30)]
    assert all(abs(r[0] - s[0]) < 0.005 and abs(r[1] - s[1]) < 0.005 for r, s in zip(res["raw"], res["lp"]))
    assert max(abs(s[2]) for s in res["lp"][10:]) < 0.5 * max(abs(r[2]) for r in res["raw"][10:])  # calmer heading


def test_pace_caps_the_closing_speed_near_the_ball():
    b = Brain(BLUE, F)
    c = F.ball_radius + F.robot_radius
    assert b._pace(Pose(-c - 0.01, 0, 0), (0.0, 0.0), Cmd(0.75, 0, 0), FAST).vx < FAST["contact_vx"] + 0.02
    assert b._pace(Pose(-c - 0.6, 0, 0), (0.0, 0.0), Cmd(0.75, 0, 0), FAST).vx == 0.75  # outside the zone
    assert b._pace(Pose(-c - 0.1, 0, math.pi), (0.0, 0.0), Cmd(0.75, 0, 0), FAST).vx == 0.75  # ball behind


def test_decel_brakes_faster_than_accel():
    q = {**P, "max_vx": 0.75, "accel_vx": 1.0, "decel_vx": 3.0, "accel_wz": 4.0, "decel_wz": 2.0, "max_wz": 2.0}
    assert abs(shape(Cmd(0.3, 0, 0), Cmd(0.7, 0, 0), 0.1, q).vx - 0.4) < 1e-9
    assert abs(shape(Cmd(0.75, 0, 0), Cmd(0.3, 0, 0), 0.1, q).vx - 0.4) < 1e-9
    assert abs(shape(Cmd(0.1, 0, 2.0), Cmd(0.1, 0, 0.5), 0.1, q).wz - 0.9) < 1e-9  # turning harder: accel_wz
    assert abs(shape(Cmd(0.1, 0, -2.0), Cmd(0.1, 0, 0.5), 0.1, q).wz - 0.3) < 1e-9  # reversing: decel_wz


def test_goalie_speed_cap():
    b = Brain(BLUE, WF)
    q = {**FAST, "role_mode": "defend", "goalie_vmax": 0.45}
    gx = -WF.length / 2 + q["goalie_dist"]
    for cmd, d in run(b, lambda t: world(t, (gx, -0.15, math.pi / 2), (gx + 0.6, 0.5)), 30, q):
        assert d["phase"] == "guard" and cmd.vx <= 0.45 + 1e-9
    assert cmd.vx > 0.44  # k_goalie * 0.6 m wants 3.6 m/s


def test_goalie_ramps_faster_on_its_line():
    gx = -WF.length / 2 + FAST["goalie_dist"]
    w = lambda t: world(t, (gx, -0.15, math.pi / 2), (gx + 0.6, 0.5))  # noqa: E731
    q = {**FAST, "role_mode": "defend", "accel_vx": 0.6}
    fast = run(Brain(BLUE, WF), w, 9, q)
    slow = run(Brain(BLUE, WF), w, 9, {**q, "gk_accel_vx": 0.0})
    assert all(d["phase"] == "guard" for _, d in fast)
    assert fast[-1][0].vx > slow[-1][0].vx + 0.1 and abs(slow[-1][0].vx - 9 * q["accel_vx"] / 30) < 1e-6


def test_shape_gives_up_sideways_speed_while_turning():
    q = {**P, "max_vy": 0.3, "accel_vy": 0.5, "max_wz": 2.0, "accel_wz": 4.0, "vy_wz_full": 1.0}
    c = shape(Cmd(0.0, 0.3, 0.6), Cmd(0.0, 0.3, 0.6), 1 / 30, q)
    assert abs(c.vy - 0.3 * (1 - 0.6)) < 1e-9 and c.wz == 0.6  # vy gives way at once, the turn is kept
    assert shape(Cmd(0.0, -0.3, 1.5), Cmd(0.0, -0.3, 1.2), 1 / 30, q).vy == 0.0  # past vy_wz_full: no sideways
    assert abs(shape(Cmd(0.0, 0.3, 0.0), Cmd(), 0.1, q).vy - 0.05) < 1e-9  # not turning: the usual accel_vy ramp
    c = shape(Cmd(0.0, 0.3, 1.0), Cmd(0.0, 0.0, 0.0), 0.1, q)  # the cap uses the shaped (ramping) wz
    assert abs(c.wz - 0.4) < 1e-9 and abs(c.vy - 0.05) < 1e-9
    d = {**P, "max_vy": 0.3, "max_wz": 2.0}   # TUNE default
    c = shape(Cmd(0.0, 0.3, 0.65), Cmd(0.0, 0.3, 0.65), 1 / 30, d)
    assert abs(c.vy) <= 0.3 * max(0.0, 1 - 0.65 / TUNE["vy_wz_full"]) + 1e-9 and abs(c.vy) < 0.2


def test_shape_gives_up_sideways_speed_at_speed():
    """vy_vx_max on: no vy at |vx| >= vy_vx_max (the fast gait), full vy below 0.8 of it, linear between; the bigger of
    the shaped vx and its target counts, so a speed-up drops vy first. Off (0) = vy kept at any vx."""
    q = {**P, "max_vx": 0.8, "max_vy": 0.3, "accel_vx": 1.2, "accel_vy": 0.5, "vy_vx_max": 0.5}
    dt = 1 / 30
    assert shape(Cmd(0.79, -0.28, 0.0), Cmd(0.79, -0.28, 0.0), dt, q).vy == 0.0        # the Dec 2 tilt moment
    assert shape(Cmd(0.79, -0.28, 0.0), Cmd(0.79, -0.28, 0.0), dt, {**q, "vy_vx_max": 0.0}).vy == -0.28   # off
    assert shape(Cmd(0.3, -0.28, 0.0), Cmd(0.3, -0.28, 0.0), dt, q).vy == -0.28        # slow: untouched
    assert abs(shape(Cmd(0.45, 0.2, 0.0), Cmd(0.45, 0.2, 0.0), dt, q).vy - 0.15) < 1e-9   # half way: half max_vy
    assert shape(Cmd(0.8, 0.2, 0.0), Cmd(0.3, 0.2, 0.0), dt, q).vy == 0.0              # speeding up: vy goes first
    assert merged({})["vy_vx_max"] == 0.0                                               # off in DEFAULTS


def test_keeper_entering_guard_off_heading_turns_before_strafing():
    """Nov 30 floor fall: guard took over 40-75 deg off the sideways heading and 5-20 cm off the line; it commanded
    vy 0.3 (depth correction) + wz 0.65-1.1 (heading) together. The shaped output keeps them apart (without the cap
    this case reaches vy -0.3 at wz -0.79)."""
    gx = -WF.length / 2 + FAST["goalie_dist"]
    q = {**FAST, "role_mode": "defend", "max_vy": 0.3, "max_wz": 2.0, "accel_wz": 4.0}
    w = lambda t: world(t, (gx + 0.05, -0.2, math.pi / 2 + math.radians(60)), (gx + 1.2, 0.3))  # noqa: E731
    out = run(Brain(BLUE, WF), w, 30, q)
    assert all(d["phase"] == "guard" for _, d in out)
    assert max(abs(c.wz) for c, _ in out) > 0.5  # it does turn
    for c, _ in out:
        assert abs(c.vy) <= 0.3 * max(0.0, 1 - abs(c.wz) / TUNE["vy_wz_full"]) + 1e-9
        assert not (abs(c.vy) >= 0.2 and abs(c.wz) >= 0.3)


def mworld(t, me, ball, bv=(0.0, 0.0)):
    """One robot (blue) and a ball with a velocity."""
    return World(t, Ball(ball[0], ball[1], bv[0], bv[1], t), {"blue": RobotObs("blue", Pose(*me), t)})


def test_solo_defends_a_ball_rolling_at_goal_and_attacks_otherwise():
    q = {**P, "solo_hold_s": 2.0}   # (observations > 1 s apart: the contested-ball model restarts, no "touches")
    b = Brain(BLUE, F)
    me = (0.6, 0.0, 0.0)  # upfield, facing the attack goal
    _, d = b.decide(mworld(0.0, me, (0.3, 0.0)), q)
    assert d["role"] == "attack"  # resting ball in midfield
    _, d = b.decide(mworld(2.1, me, (0.3, 0.0), (-1.5, 0.05)), q)
    assert d["role"] == "defend"  # reaches our goal line well inside the horizon
    _, d = b.decide(mworld(3.2, me, (-0.2, 0.0)), q)
    assert d["role"] == "defend"  # ball stopped, but the hold has not passed
    _, d = b.decide(mworld(4.3, me, (-0.2, 0.0)), q)
    assert d["role"] == "attack" and "rule" not in d   # no pressure: the plain solo rule
    for bv in ((0.8, 0.0), (-0.6, 0.9)):  # rolling away; rolling toward our end but well wide of the mouth
        b = Brain(BLUE, F)
        _, d = b.decide(mworld(0.0, me, (0.3, 0.0), bv), q)
        assert d["role"] == "attack", bv
    b = Brain(BLUE, F)  # slow but moving inside our third: defend
    _, d = b.decide(mworld(0.0, me, (-0.9, 0.3), (-0.2, 0.0)), q)
    assert d["role"] == "defend"


def test_ball_prediction_decelerates_and_stops():
    b = Brain(BLUE, F)
    q = {**P, "ball_decel": 0.5}
    assert b._ball_at((0.0, 0.0), (1.0, 0.0), 1.0, q)[0] == 0.75
    assert b._ball_at((0.0, 0.0), (1.0, 0.0), 9.0, q)[0] == 1.0  # stopped after 2 s, 1 m
    T, y = b._arrival((0.0, 0.0), (-1.0, 0.0), -0.75, q)
    assert abs(T - 1.0) < 1e-9 and y == 0.0
    assert b._arrival((0.0, 0.0), (-1.0, 0.0), -1.2, q)[0] == math.inf  # stops 1 m out


def test_return_goes_round_a_slow_ball_and_backs_while_turning():
    q = {**P, "role_mode": "defend", "return_back_vx": 0.25}
    b = Brain(BLUE, F)
    res = run(b, lambda t: mworld(t, (0.2, 0.0, 0.0), (-0.3, 0.02)), 10, q)
    cmd, d = res[-1]
    assert d["phase"] == "return" and "via" in d
    clear = F.ball_radius + F.robot_radius + q["clear_margin"]
    assert math.hypot(d["via"][0] + 0.3, d["via"][1] - 0.02) >= clear
    assert cmd.vx < 0  # goal is behind: backing toward it while turning round
    b = Brain(BLUE, F)  # a ball coming at goal is worth touching: no detour
    _, d = b.decide(mworld(0.0, (0.2, 0.0, 0.0), (-0.3, 0.02), (-0.8, 0.0)), q)
    assert d["phase"] in ("return", "block") and "via" not in d


def test_block_steps_into_the_ball_path_when_the_line_is_too_far():
    q = {**P, "max_vx": 0.75, "return_vx": 1.5, "max_wz": 1.0}
    b = Brain(BLUE, F)
    K = b._block(Pose(-0.5, 0.2, -math.pi / 2), (0.8, 0.0), (-1.6, 0.0), q)
    assert K is not None and abs(K[1]) < 0.02 and -1.065 < K[0] < 0.8
    assert b._block(Pose(-1.0, 0.0, math.pi / 2), (0.8, 0.0), (-1.6, 0.0), q) is None  # line is reachable


def test_fast_yaw_bias_applies_only_in_the_fast_gait():
    q = {**P, "act_lag_s": 0.0, "fast_yaw_bias_deg": -8.0}
    b = Brain(BLUE, F)
    for vx, want in ((0.3, 0.0), (0.75, -8.0)):
        b.hist = [(0.0, vx, 0.0, 0.0)]
        b.out = Cmd(vx, 0.0, 0.0)
        pose = b._predict(Pose(0.0, 0.0, 0.0), 0.0, 0.0, q)
        assert abs(math.degrees(pose.yaw) - want) < 1e-6
    b.hist = [(0.0, 0.75, 0.0, 0.0)]  # dead reckoning walks along the corrected heading
    pose = b._predict(Pose(0.0, 0.0, 0.0), 0.0, 1.0, q)
    assert pose.y < -0.09 and abs(math.degrees(pose.yaw) + 8.0) < 1e-6
    assert DEFAULTS["fast_yaw_bias_deg"] == -8.0   # the floor step test: the fast gait walks ~8 deg right


DR = {**P, "max_vx": 0.75, "max_wz": 2.0, "accel_vx": 1.2, "decel_vx": 2.0, "max_vy": 0.3, "role_mode": "attack"}
DR3 = DR


def test_sim_ball_curve_bends_slow_balls_more_than_fast_ones():
    from fc.sim import Sim
    turn = {}
    for v in (0.3, 1.0):
        sim = Sim(F, [BLUE], {"sim_errors": 0, "sim_ball_curve": 0.08, "sim_ball_decel": 0.0}, 1)
        sim.reset("attack_solo", robots=[])
        sim.curve = 0.08
        sim.kick(0.0, 0.0, v, 0.0)
        sim.curve = 0.08
        sim.step({}, 0.5)
        turn[v] = math.atan2(sim.ball[3], sim.ball[2])
    assert turn[0.3] > 2.5 * turn[1.0] > 0


def test_dribble_meets_a_rolling_ball_ahead_and_carries_it_near_centre():
    b = Brain(BLUE, F)
    w = World(0.0, Ball(0.0, -0.4, 0.0, 0.4, 0.0), {"blue": RobotObs("blue", Pose(-0.9, -0.4, 0.0), 0.0)})
    _, d = b.decide(w, DR)
    assert d["intercept"][1] > -0.3  # aims where the ball will be, not where it is
    b = Brain(BLUE, F)  # behind the ball on our (offset) line: carry, firm hit, gentle turning
    side = DEFAULTS["dribble_side_m"]
    res = run(b, lambda t: world(t, (-0.29, side, 0.0), (0.0, 0.0)), 30, DR)
    cmd, d = res[-1]
    assert d["phase"] in ("dr_carry", "dr_chase", "dr_shot") and cmd.vx >= 0.45 and abs(cmd.wz) < 0.5
    assert abs(d["lat"]) < 0.01


def test_dribble_keeps_the_ball_beside_the_nose_on_the_field_centre_side():
    """The robot walks dribble_side_m beside the ball line (the ball in front of a front leg, not under the chest),
    on the far side from the centre line, so the ball sits toward the middle; by a side fence where that line is
    outside the keep-in area it takes the other side."""
    side = DEFAULTS["dribble_side_m"]
    assert 0.08 <= side <= 0.12
    for by in (0.5, -0.5):
        b = Brain(BLUE, F)
        _c, d = b.decide(world(0.0, (-0.6, by, 0.0), (0.0, by)), DR)
        assert b.dr_side * by > 0          # robot on the outside of the ball line, ball toward the middle
    b = Brain(BLUE, F)
    yb = F.width / 2 - P["wall_margin_m"] - 0.02   # pushing along the side fence: the outside line is off the field
    assert b._dr_side((0.0, yb), (1.0, 0.0), (0.0, 1.0), merged(DR)) == -side


def test_dribble_turning_is_bounded_by_lateral_acceleration():
    b = Brain(BLUE, F)
    b.out = Cmd(0.7, 0.0, 0.0)
    for i in range(10):
        cmd, _ = b.decide(world(i / 30, (-1.0, 0.5, -0.6), (0.3, 0.0)), DR)
        v = max(cmd.vx, 0.2)
        assert abs(cmd.wz) <= TUNE["dribble_alat"] / v + 0.15 or cmd.vx < 0.05


def test_dribble_speed_law_arcs_instead_of_a_75_deg_cliff_and_spins_with_hysteresis():
    """spin_deg on: v_des = max_vx cos^2(alpha) but >= arc_vx while the carrot is within spin_deg of the nose; a turn
    on the spot (v_des 0) only beyond spin_deg, kept until under spin_out_deg. Off (0) = the old 75 deg cliff."""
    q = {**DR, "max_alat": 1.0, "dribble_side_m": 0.0}   # play's values
    on = {**q, "spin_deg": 110.0}
    # behind the ball on its line, nose 90 deg off it: the carrot (on the line, ahead) is ~90 deg to the right
    w = lambda t, yaw: world(t, (-0.6, 0.0, yaw), (0.0, 0.0))
    _c, d = Brain(BLUE, F).decide(w(0.0, math.radians(90)), q)
    assert d["v_des"] == 0.0                                    # off: past 75 deg the old law stops
    b = Brain(BLUE, F)
    _c, d = b.decide(w(0.0, math.radians(90)), on)
    assert not b.dr_spin and abs(d["v_des"] - TUNE["arc_vx"]) < 1e-9   # on: an arc at arc_vx instead
    _c, d = Brain(BLUE, F).decide(world(0.0, (-0.8, -0.5, 0.3), (0.0, 0.0)), on)   # off the line: chase
    alpha = math.atan2(d["target"][1] + 0.5, d["target"][0] + 0.8) - 0.3
    assert d["phase"] == "dr_chase" and 0.3 < alpha < 1.2
    assert TUNE["arc_vx"] < d["v_des"] <= q["max_vx"] * math.cos(alpha) ** 2 + 0.01   # cos^2 of the bearing
    b = Brain(BLUE, F)  # hysteresis: beyond spin_deg it spins and keeps spinning until under spin_out_deg
    seq = [(150, True), (95, True), (75, True), (60, False), (95, False)]
    for i, (deg, spinning) in enumerate(seq):
        cmd, d = b.decide(w(i / 30, math.radians(deg)), on)
        assert b.dr_spin == spinning, deg
        assert (d["v_des"] == 0.0) == spinning
    assert merged({})["spin_deg"] == 0.0                         # off in DEFAULTS


def test_dribble_route_to_chase_hands_the_carrot_over_without_a_jump():
    """carrot_blend_deg on: just past the route -> chase boundary (|phi| = behind_cone_deg) the chase carrot starts as
    the route's and blends to its own over carrot_blend_deg of phi, so crossing the boundary (either way) does not move
    the aim point. Off (0): the carrot bearing jumps ~80-90 deg at the switch (run 20261202T072926Z: median 59 deg)."""
    q = {**DR, "max_alat": 1.0, "dribble_side_m": 0.0}
    cone = TUNE["behind_cone_deg"]

    def at(b, i, deg, prm, r=0.6):   # robot r from the ball (push direction +x) at angle phi = deg, facing the ball
        x, y = r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
        _c, d = b.decide(world(i / 30, (x, y, math.atan2(-y, -x)), (0.0, 0.0)), prm)
        return d["phase"], math.degrees(math.atan2(d["target"][1] - y, d["target"][0] - x))

    for bd, ok in ((0.0, lambda j: j > 45), (30.0, lambda j: j < 10)):
        prm = {**q, "carrot_blend_deg": bd}
        b = Brain(BLUE, F)
        (ph0, b0), (ph1, b1) = at(b, 0, cone - 1, prm), at(b, 1, cone + 1, prm)     # route -> chase
        (ph2, b2), (ph3, b3) = at(b, 2, cone - 14, prm), at(b, 3, cone - 16, prm)   # chase -> route (hysteresis)
        assert (ph0, ph1, ph2, ph3) == ("dr_route", "dr_chase", "dr_chase", "dr_route")
        for j in (abs(wrap(math.radians(b1 - b0))), abs(wrap(math.radians(b3 - b2)))):
            assert ok(math.degrees(j)), (bd, math.degrees(j))
    for deg in (cone - 30, cone + 35):   # outside the hand-over band: the same carrot as before
        assert at(Brain(BLUE, F), 0, deg, q) == at(Brain(BLUE, F), 0, deg, {**q, "carrot_blend_deg": 30.0})
    assert merged({})["carrot_blend_deg"] == 0.0


def test_dribble_snaps_to_a_deflected_ball():
    b = Brain(BLUE, F)
    mk = lambda t, vx, vy: World(t, Ball(0.0, 0.0, vx, vy, t), {"blue": RobotObs("blue", Pose(-0.4, 0.0, 0.0), t)})
    for i in range(5):
        b.decide(mk(i / 30, 0.4, 0.0), DR)
    _, d = b.decide(mk(6 / 30, 0.0, 0.5), DR)  # knocked sideways
    assert d.get("deflect") == 1 and b.deflects == 1 and d["intercept"][1] > 0.1


def test_dribble_line_mode_slides_off_lateral_error_without_turning():
    b = Brain(BLUE, F)
    cmd, d = b.decide(world(0.0, (-0.45, DEFAULTS["dribble_side_m"] + 0.06, 0.0), (0.0, 0.0)), DR3)
    assert b.dr_line and d["phase"].startswith("dr_")
    assert cmd.vy < 0 and abs(cmd.wz) < 0.05  # robot left of the line: slide right, small error inside the deadband


def test_dribble_commits_to_a_turn_direction_before_reversing():
    b = Brain(BLUE, F)
    b.dr_sg = 1.0  # turning left
    w = lambda t: world(t, (-0.6, 0.0, math.radians(25)), (0.0, 0.0))  # heading 25 deg left of the line: turn right
    b.decide(w(0.0), DR3)
    assert b.dr_sg == 1.0 and b.dr_flip_t is not None  # the reversal waits
    for i in range(1, 12):
        b.decide(w(i / 30), DR3)
    assert b.dr_sg == -1.0  # ... at most dribble_commit_s


def test_solo_reach_attacks_a_shot_it_can_meet_first():
    q = {**DR3, "role_mode": "auto"}
    w = mworld(0.0, (-0.8, 0.0, 0.0), (0.3, 0.0), (-0.8, 0.0))  # between the ball and our goal, facing it
    _, d = Brain(BLUE, F).decide(w, q)
    assert d["role"] == "attack"
    w = mworld(0.0, (0.9, 0.0, 0.0), (0.3, 0.0), (-0.8, 0.0))  # upfield of the ball: cannot get there first
    _, d = Brain(BLUE, F).decide(w, q)
    assert d["role"] == "defend"


VH = P


def feed(b, q, t0, n, B0, v0, me, decel=0.149, dt=1 / 30):
    """Ball rolling from B0 at v0 under the rolling model, n frames from t0 -> (last (cmd, dbg), t, B, v)."""
    (x, y), (vx, vy), out = B0, v0, None
    for i in range(n):
        out = b.decide(mworld(t0 + i * dt, me, (x, y), (vx, vy)), q)
        sp = math.hypot(vx, vy)
        if sp > 0:
            ns = max(0.0, sp - decel * dt)
            x, y, vx, vy = x + vx * dt, y + vy * dt, vx * ns / sp, vy * ns / sp
    return out, t0 + n * dt, (x, y), (vx, vy)


def test_contest_flags_touches_the_rolling_model_cannot_explain():
    b, me = Brain(BLUE, F), (1.0, 0.6, math.pi)
    (_c, d), t, B, _v = feed(b, VH, 0.0, 30, (-0.3, 0.0), (0.4, 0.0), me)
    assert d["ball_state"] == "free" and b.touches == 0  # decelerating as modelled: trusted
    (_c, d), t, B, _v = feed(b, VH, t, 8, B, (-0.2, 0.45), me)  # someone touches it
    assert d["ball_state"] == "contested" and b.touches == 1
    (_c, d), t, B, _v = feed(b, VH, t, 45, B, _v, me)  # rolls on untouched
    assert d["ball_state"] == "free" and b.touches == 1


def test_contest_ignores_our_own_push_but_not_a_sideways_kick():
    b, me = Brain(BLUE, F), (-0.28, 0.0, 0.0)  # right behind the ball
    q = {**VH, "role_mode": "attack"}
    (_c, d), t, B, _v = feed(b, q, 0.0, 10, (0.0, 0.0), (0.0, 0.0), me)
    (_c, d), t, B, _v = feed(b, q, t, 8, B, (0.5, 0.0), me)  # pushed away from us: our touch
    assert b.touches == 0 and d["ball_state"] == "free"
    (_c, d), t, B, _v = feed(b, q, t, 8, B, (0.1, 0.5), me)  # kicked sideways: someone else
    assert b.touches == 1 and d["ball_state"] == "contested"


def test_hard_roles_commit_to_defending_until_the_ball_is_clearly_away():
    b, me = Brain(BLUE, F), (0.8, 0.0, math.pi)  # upfield
    q = VH
    t, B = 0.0, (-0.2, 0.3)
    for v in ((-0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)):  # someone dribbles it in our half
        (_c, d), t, B, _v = feed(b, q, t, 12, B, v, me)
    assert d["role"] == "defend" and d["ball_state"] == "contested" and "rule" in d
    t_def = b.role_t
    (_c, d), t, B, _v = feed(b, q, t, 30, B, (0.0, 0.0), me)  # stops in our half, free: still defending
    assert d["role"] == "defend" and b.role_t == t_def
    (_c, d), t, B, _v = feed(b, q, t, 60, (0.7, 0.0), (0.0, 0.0), me)  # ball in the opponent half
    assert d["role"] == "attack" and t - b.role_t < 2.0 and b.role_t - t_def >= q["hr_hold_s"]


def test_a_coach_task_turns_the_vs_human_features_off():
    b, me = Brain(BLUE, F), (0.8, 0.0, math.pi)
    q = {**VH, "coach_task": "defend"}
    t, B = 0.0, (-0.2, 0.3)
    for v in ((-0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)):
        (_c, d), t, B, _v = feed(b, q, t, 12, B, v, me)
    assert not b.solo and "rule" not in d and "ball_state" not in d and b.touches == 0 and d["task"] == "defend"


def test_occluded_pose_dead_reckons_slower_then_stops():
    q = {**DR3, "pose_stale_s": 0.6}
    b, me = Brain(BLUE, F), (-0.8, 0.0, 0.0)
    for i in range(30):
        c, d = b.decide(world(i / 30, me=me, ball=(0.0, 0.0)), q)
    v_seen = c.vx
    for i in range(30):  # tag hidden from t = 1.0
        c, d = b.decide(world(1.0 + i / 30, me=me, ball=(0.0, 0.0), me_t=29 / 30), q)
    assert d["occluded"] == "pose" and 0 < c.vx < v_seen
    c, d = b.decide(world(2.6, me=me, ball=(0.0, 0.0), me_t=29 / 30), q)
    assert d["phase"] == "pose_stale" and c.vx == 0.0
    c, d = Brain(BLUE, F).decide(world(2.0, me=me, ball=(0.0, 0.0), me_t=1.0), {**q, **TASK})
    assert d["phase"] == "pose_stale"


def test_hidden_ball_keeps_the_estimate_then_guards_the_goal_centre():
    q = P
    me = (-0.5, 0.3, 0.0)

    def w(t, tb):
        return World(t, Ball(0.2, 0.0, 0.3, 0.0, tb), {"blue": RobotObs("blue", Pose(*me), t)})
    b = Brain(BLUE, F)
    for i in range(10):
        b.decide(w(i / 30, i / 30), q)
    tl = 9 / 30
    _c, d = b.decide(w(tl + 1.5, tl), q)
    assert d["ball_state"] == "occluded" and d["occluded"] == "ball" and d["ball"][0] > 0.4  # rolled on
    _c, d = b.decide(w(tl + 2.5, tl), q)
    assert d["phase"] == "hold_goal" and d["role"] == "defend" and abs(d["target"][1]) <= 1e-9
    _c, d = Brain(BLUE, F).decide(w(1.5, 0.0), {**q, **TASK})
    assert d["phase"].startswith("ball_lost")


def test_keep_in_area_is_fence_segments_with_open_goal_mouths():
    """Owner, Dec 1: the margin is from the fence only; mouth and goal interior are open; posts and nets keep the
    body goal_clear_m away (centre robot_radius + goal_clear_m)."""
    b = Brain(BLUE, F)
    hl, hw, gw, gd = F.length / 2, F.width / 2, F.goal_width / 2, F.goal_depth
    m, g = P["wall_margin_m"], F.robot_radius + P["goal_clear_m"]
    assert m == 0.20 and abs(g - 0.26) < 1e-9
    x, y = b._clamp_field((hl + 1, hw + 1), P)   # corner: the fence margin on both fences
    assert abs(x - (hl - m)) < 1e-9 and abs(y - (hw - m)) < 1e-9
    x, y = b._clamp_field((hl + 1, 0.0), P)      # behind the goal: in the goal, the back net's margin
    assert abs(x - (hl + gd - g)) < 1e-9 and x > hl and y == 0.0
    assert b._out(hl + gd - g, 0.0, P) == 0.0 and b._out(hl - 0.1, 0.0, P) == 0.0   # on / inside the goal line: free
    assert b._out(hl - m, gw + 0.3, P) < 1e-9     # beside the mouth: the fence margin only
    x, y = b._clamp_field((hl - 0.05, gw - 0.05), P)   # at the post: walked round it
    assert math.hypot(x - hl, y - gw) >= g - 1e-6
    x, y = b._clamp_field((hl + 0.02, gw - 0.05), P)   # inside the goal by the side net: off the net
    assert y <= gw - g + 1e-9
    d = {round(dd, 6) for dd, *_ in (b._seg(0.0, 0.0, w) for w in b._walls(P))}
    assert round(hw, 6) in d   # the side fences are walls; a target in the open is untouched
    assert b._clamp_field((0.3, -0.2), P) == (0.3, -0.2)


def test_keeper_guard_and_goal_line_are_not_pushed_out_of_the_mouth():
    b = Brain(BLUE, F)
    s = -1.0
    G = b._clamp_field((s * (F.length / 2 - P["goalie_dist"]), 0.15), P)
    assert G == (s * (F.length / 2 - P["goalie_dist"]), 0.15)
    cmd, hit = b._fence_guard(Pose(-F.length / 2, 0.0, math.pi), Cmd(0.3, 0.0, 0.0), P)  # on the line, backing in
    assert cmd.vx > 0.0   # may still step into its goal (the back net is 0.3 m behind)


def test_fence_guard_stops_walking_into_a_fence_and_pushes_away():
    b = Brain(BLUE, F)
    pw = {**P, "wall_margin_m": 0.28, "max_vx": 0.75, "max_vy": 0.3}
    hw = F.width / 2
    near = Pose(0.0, hw - 0.20, math.pi / 2)  # 20 cm from the north fence, facing it
    cmd, hit = b._fence_guard(near, Cmd(0.75, 0.0, 0.0, "x"), pw)
    assert hit and cmd.vx < 0.05  # can no longer close in (backs off slightly)
    far = Pose(0.0, 0.0, math.pi / 2)
    cmd, hit = b._fence_guard(far, Cmd(0.75, 0.0, 0.0, "x"), pw)
    assert not hit and cmd.vx == 0.75
    along = Pose(0.0, hw - 0.22, 0.0)  # walking along the fence is allowed (no push: guards only slow)
    cmd, hit = b._fence_guard(along, Cmd(0.5, 0.0, 0.0, "x"), pw)
    assert hit and abs(cmd.vx - 0.5) < 1e-9 and cmd.vy == 0.0
    back = Pose(0.0, hw - 0.22, -math.pi / 2)  # backing toward it: slowed, never turned into forward
    cmd, hit = b._fence_guard(back, Cmd(-0.3, 0.0, 0.0, "x"), pw)
    assert hit and -0.2 < cmd.vx <= 0.0
    cmd, hit = b._fence_guard(Pose(0.0, hw - 0.15, math.pi / 2), Cmd(0.0, 0.0, 0.0, "x"), pw)
    assert cmd.vx == 0.0          # past the stop line: no push (a guard only caps the speed toward the fence)


def test_wall_ball_banks_toward_goal_and_keeps_the_contact_point_off_the_fence():
    b = Brain(BLUE, F)
    pw = {**P, "wall_margin_m": 0.28, "wall_ball_m": 0.32}
    B = (0.0, F.width / 2 - F.ball_radius - 0.01)  # ball on the north fence
    u = b._dr_dir(B, pw)
    assert u[0] > 0.3 and u[1] > 0  # toward the attacked (east) goal, into the fence: comes off it into the field
    c = F.ball_radius + F.robot_radius + 0.03
    assert b._out(B[0] - u[0] * c, B[1] - u[1] * c, pw, u) == 0.0   # the stage clears the fence by the footprint
    assert b._wall_aim((0.0, 0.0), (F.length / 2, 0.0), pw) is None  # open field: unchanged


def test_fence_ball_footprint_push_is_shallow_and_the_guard_lets_a_parallel_body_slide():
    """Run 20261202T105229Z (t 69-236 s): the 0.18 m circle forced a 40-45 deg push into the fence for a ball on it
    (stage 0.30 m behind it 0.2 m off the fence); the robot lined up 35-42 deg into the fence, the guard capped it at
    0 and it pinned the ball ~80 s twice. The body is an oriented footprint (half-width along the fence, half-length
    facing it): the push is ~20 deg, a robot walking along the fence inside the old circle keeps its speed, and one
    facing the fence still stops at its nose."""
    b = Brain(BLUE, FLOOR)
    q = P
    hw = FLOOR.width / 2
    for x in (-1.0, 0.0, 0.8):
        for sy in (-1.0, 1.0):
            B = (x, sy * (hw - 0.008))     # tracked 8 mm off the fence line (the floor log): 81 mm beyond the ball
            u = b._dr_dir(B, q)
            into = math.degrees(math.asin(sy * u[1]))
            assert u[0] > 0 and 10.0 <= into <= 20.0 + 1e-6, (x, sy, into)   # was 45: along toward the attack goal
    rw, rl, rm = P["body_half_w"], P["body_half_l"], P["body_margin"]
    fast = {**P, "max_vx": 0.8, "max_vy": 0.3, "wall_brake": 0.5}
    along = Pose(0.0, hw - 0.15, 0.0)    # walking along the north fence 0.15 m off it (inside the old 0.18 circle)
    cmd, _ = b._fence_guard(along, Cmd(0.5, 0.0, 0.0, "x"), fast)
    assert cmd.vx == 0.5 and cmd.vy == 0.0
    cmd, _ = b._fence_guard(along, Cmd(0.5, 0.1, 0.0, "x"), fast)   # sideways into it: cut, forward kept
    assert cmd.vx == 0.5 and cmd.vy <= 1e-9
    a = math.radians(20)                 # 20 deg into it at its stop line: the forward share runs on along the fence
    ang = Pose(0.0, hw - (rw * math.cos(a) + rl * math.sin(a) + rm), a)
    cmd, hit = b._fence_guard(ang, Cmd(0.4, 0.05, 0.0, "x"), fast)
    assert hit and cmd.vx >= 0.4 * math.cos(a) ** 2 - 1e-6
    c, s = math.cos(a), math.sin(a)
    assert s * cmd.vx + c * cmd.vy <= 1e-9                           # nothing toward the fence
    facing = Pose(0.0, hw - (rl + rm + 0.01), math.pi / 2)            # facing it 1 cm before its nose stop line
    cmd, _ = b._fence_guard(facing, Cmd(0.5, 0.0, 0.0, "x"), fast)
    assert cmd.vx <= math.sqrt(2 * 0.5 * 0.01) + 1e-9                  # only what brakes before the nose touches
    cmd, _ = b._fence_guard(Pose(0.0, hw - 0.15, math.pi / 2), Cmd(0.5, 0.0, 0.0, "x"), fast)
    assert abs(cmd.vx) < 1e-9                                         # past it (0.15 < 0.19): stopped, no reverse
    # the dribble carrot beyond the fence is kept at the walking-along clearance, not the 0.2 m target margin
    from fc.brain import ALONG
    assert abs(b._clamp_field((0.5, hw + 0.3), q, ALONG)[1] - (hw - rw - rm)) < 1e-9
    assert abs(b._clamp_field((0.5, hw + 0.3), q)[1] - (hw - q["wall_margin_m"])) < 1e-9


def test_own_end_fence_ball_is_pushed_away_from_our_mouth():
    """Device-free (review Dec 2): blue (attacks +x), ball on its own end fence beside the mouth at (-1.536, 0.9) was
    pushed (-0.42, -0.91): along the end fence toward its own mouth. Never toward our own goal line, except along our
    end fence away from the mouth."""
    q = P
    hl, gw = FLOOR.length / 2, FLOOR.goal_width / 2
    for cfg, sx in ((BLUE, -1.0), (RED, 1.0)):
        b = Brain(cfg, FLOOR)
        for y in (0.75, 0.9, -0.9, -0.8):
            B = (sx * 1.536, y)
            u = b._dr_dir(B, q)
            assert u[1] * y > 0, (cfg.id, B, u)                         # away from the mouth, toward the side fence
            if u[0] * sx > 0:                                           # any backward share: off the mouth
                assert abs(B[1] + u[1] / u[0] * (sx * hl - B[0])) > gw + FLOOR.ball_radius
        assert b._dr_dir((sx * 1.536, 1.2), q)[0] * sx < 0              # near the corner too: out along the side fence
        for B in ((0.0, 0.0), (sx * 0.8, 0.4), (sx * 0.3, -1.3)):      # open field / side fence: never backward
            assert b._dr_dir(B, q)[0] * sx <= 1e-9


FLOOR = Field(length=3.33, width=2.87, goal_width=1.27, goal_depth=0.30, ball_radius=0.089, robot_radius=0.18)


def test_side_fence_ball_pushed_along_it_and_corner_ball_left_alone():
    """Run 20261202T081924Z t 58-61 s: red pressed a corner ball 4 s. wall_along_deg: a side-fence ball is pushed
    along the fence toward the attack goal, angled inward; a corner ball is not pressed (the attacker stands off)."""
    b = Brain(BLUE, WF)
    q = P
    B = (0.0, -WF.width / 2 + WF.ball_radius + 0.01)
    u = b._wall_aim(B, (WF.length / 2, 0.0), q)
    assert abs(u[0] - math.cos(math.radians(15))) < 1e-9 and u[1] > 0           # along +x, inward (+y)
    ud = b._dr_dir(B, q)                                                           # feasible: <= 30 deg into it
    assert ud[0] > 0.85 and b._out(B[0] - ud[0] * 0.3, B[1] - ud[1] * 0.3, q, ud) == 0.0
    # corner: stands off facing it, never closes in; off: dribbles at it
    Bc = (-WF.length / 2 + 0.1, -WF.width / 2 + 0.1)
    qa = {**q, **TASK, "role_mode": "attack"}
    b = Brain(RED, WF)
    pose = Pose(Bc[0] + 0.35, Bc[1] + 0.3, -2.3)
    for i in range(60):
        cmd, d = b.decide(World(i / 30, Ball(Bc[0], Bc[1], 0, 0, i / 30), {"red": RobotObs("red", pose, i / 30)}), qa)
        assert d["phase"] == "corner_hold"
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        pose = Pose(pose.x + (c * cmd.vx - s * cmd.vy) / 30, pose.y + (s * cmd.vx + c * cmd.vy) / 30, pose.yaw + cmd.wz / 30)
    assert math.hypot(pose.x - Bc[0], pose.y - Bc[1]) > 0.5
    _, d = b.decide(World(2.1, Ball(Bc[0] + 0.1, Bc[1] + 0.05, 0, 0, 2.1), {"red": RobotObs("red", pose, 2.1)}), qa)
    assert d["phase"] == "corner_hold"                    # latched: it has not moved corner_release_m yet
    _, d = b.decide(World(2.2, Ball(Bc[0] + 0.2, Bc[1] + 0.1, 0, 0, 2.2), {"red": RobotObs("red", pose, 2.2)}), qa)
    assert d["phase"].startswith("dr_")                   # out of the corner: played again


def test_corner_ball_is_a_ball_on_both_fences_and_never_aimed_into_the_corner():
    """Run 20261202T105229Z: a ball ~0.14 m clear of both fences flipped corner_hold 11 times in 70 s (a 0.32 m box,
    raw speed test, no memory) with both robots parked; a moving ball in the box was aimed diagonally into it."""
    hl, hw, br = FLOOR.length / 2, FLOOR.width / 2, FLOOR.ball_radius
    for cfg in (BLUE, RED):
        b = Brain(cfg, FLOOR)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                assert b._corner_ball((sx * (hl - br - 0.14), sy * (hw - br - 0.14)), P) is False   # the floor ball
                b.corner = None
                assert b._corner_ball((sx * (hl - 0.02), sy * (hw - 0.03)), P)   # tracked beyond the fence: on both
                b.corner = None
                for gx, gy in ((0.2, 0.2), (0.25, 0.1), (0.1, 0.25), (0.3, 0.3)):   # near both, not in it
                    B = (sx * (hl - gx), sy * (hw - gy))
                    u = b._dr_dir(B, P)
                    assert not (u[0] * sx > 1e-9 and u[1] * sy > 1e-9), (cfg.id, B, u)


def test_keeper_sweeps_a_dead_ball_off_its_line_never_goalward():
    """Run 20261202T081924Z t 138-144 s: dead ball just inside the post, keeper on guard. gk_sweep_v: the keeper pushes
    it along the goal line to the near side, out of the goal; never with a goalward component."""
    q = {**P, "role_mode": "defend", "coach_task": "defend", "gk_sweep_v": 0.1}
    hl = FLOOR.length / 2
    B = (-hl + 0.12, -0.5)                      # blue defends west: own goal line x = -hl
    keeper = (-hl + 0.2, -0.15, -math.pi / 2)    # on the goal-centre side, facing -y
    b = Brain(BLUE, FLOOR)
    _, d = b.decide(world(0.0, keeper, B), q)
    assert d["phase"].startswith("sweep_")
    u = b._sweep(Pose(*keeper), B, (0.0, 0.0), [], q)
    assert u[0] > 0 and u[1] < -0.9                                        # along -y, out of the goal (+x)
    assert Brain(BLUE, FLOOR)._sweep(Pose(*keeper), (B[0], 0.5), (0.0, 0.0), [], q)[1] > 0   # the ball's side
    _, d = Brain(BLUE, FLOOR).decide(world(0.0, keeper, B), {**q, "gk_sweep_v": 0.0})
    assert not d["phase"].startswith("sweep")                               # off: guard as before
    assert Brain(BLUE, FLOOR)._sweep(Pose(*keeper), B, (0.3, 0.0), [], q) is None        # rolling: no
    assert Brain(BLUE, FLOOR)._sweep(Pose(-hl + 0.2, -0.8, math.pi / 2), B, (0, 0), [], q) is None  # wrong side
    assert Brain(BLUE, FLOOR)._sweep(Pose(*keeper), B, (0, 0), [Pose(B[0] + 0.05, -0.85, 0.0)], q) is None  # path
    # hard guard: from the field side (ball goal-side of us) no velocity toward the ball
    g = b._sweep_guard(Pose(B[0] + 0.25, B[1] + 0.1, math.pi), B, Cmd(0.3, 0.0, 0.0))
    c = Pose(B[0] + 0.25, B[1] + 0.1, math.pi)
    wx, wy = math.cos(c.yaw) * g.vx - math.sin(c.yaw) * g.vy, math.sin(c.yaw) * g.vx + math.cos(c.yaw) * g.vy
    assert wx * (B[0] - c.x) + wy * (B[1] - c.y) <= 1e-9
    # every sweep command over a short walk: the ball is never touched from the field side
    b, pose = Brain(BLUE, FLOOR), Pose(*keeper)
    for i in range(60):
        cmd, d = b.decide(world(i / 30, (pose.x, pose.y, pose.yaw), B), q)
        cc, s = math.cos(pose.yaw), math.sin(pose.yaw)
        vx, vy = cc * cmd.vx - s * cmd.vy, s * cmd.vx + cc * cmd.vy
        gap = math.hypot(B[0] - pose.x, B[1] - pose.y) - 0.269
        if gap < 0.12 and B[0] < pose.x:   # ball goal-side of us
            assert vx * (B[0] - pose.x) + vy * (B[1] - pose.y) <= 1e-6
        pose = Pose(pose.x + vx / 30, pose.y + vy / 30, pose.yaw + cmd.wz / 30)


def test_keeper_sweep_covers_the_squeezed_ball():
    """Run 20261202T083907Z t 36-96 s: ball dead at (1.17, 0.39) pressed between blue (attack) and red (keeper)."""
    q = {**P, "coach_task": "defend", "gk_sweep_v": 0.1}
    u = Brain(RED, FLOOR)._sweep(Pose(1.35, 0.27, 1.536), (1.17, 0.39), (0.0, 0.0), [Pose(0.94, 0.37, 0.07)], q)
    assert u is not None and u[0] < 0 and u[1] > 0.9                     # out to +y, away from the east goal


def test_bodies_lean_on_a_ball_between_them_but_keep_the_gap_otherwise():
    """Run 20261202T083907Z t 36-96 s: a dead ball between the two at 0.42 m centres, both held at 0 for 60 s.
    opp_push_v: with the ball between them the floor is 2 r + opp_ball_gap_m and the closing speed <= opp_push_v."""
    q = {**P, **TASK, "opp_push_v": 0.15, "opp_ball_gap_m": -0.08}
    b, want, me = Brain(BLUE, WF), Cmd(0.4, 0.0, 0.0), Pose(0.0, 0.0, 0.0)
    o = [Pose(0.42, 0.0, 0.0)]
    assert b._opp_guard(me, want, o, P, None, (0.21, 0.0)).vx <= 1e-9            # off: held, as before
    g = b._opp_guard(me, want, o, q, None, (0.21, 0.0))
    assert 0.05 < g.vx <= 0.15 + 1e-9                                            # leans on it, slowly
    assert b._opp_guard(me, want, o, q, None, (0.21, 0.3)).vx <= 1e-9            # ball not between: the gap
    assert b._opp_guard(me, want, o, q).vx <= 1e-9                               # no ball: the gap
    # run 20261202T090914Z: a carry toward a robot 0.8 m away with the ball between was held at 0.15: not any more
    far = Brain(BLUE, WF)._opp_guard(me, Cmd(0.6, 0.0, 0.0), [Pose(0.8, 0.0, 0.0)], q, None, (0.25, 0.0))
    assert far.vx > 0.4
    floor =2 * WF.robot_radius + q["opp_ball_gap_m"]
    assert b._opp_guard(me, want, [Pose(floor, 0, 0)], q, None, (floor / 2, 0.0)).vx <= 1e-9   # new floor holds
    # two robots driven straight at each other with no ball between: never under 2 r + opp_gap_m
    a, c = Brain(BLUE, WF), Brain(RED, WF)
    pa, pc, mind = Pose(-0.4, 0.0, 0.0), Pose(0.4, 0.0, math.pi), 9.0
    for i in range(150):
        ga = a._opp_guard(pa, Cmd(0.3, 0, 0), [pc], q, None, (0.0, 1.0))
        gc = c._opp_guard(pc, Cmd(0.3, 0, 0), [pa], q, None, (0.0, 1.0))
        a.out, c.out = ga, gc
        pa, pc = Pose(pa.x + ga.vx / 30, 0, 0), Pose(pc.x - gc.vx / 30, 0, math.pi)
        mind = min(mind, pc.x - pa.x)
    assert mind >= 2 * WF.robot_radius + DEFAULTS["opp_gap_m"] - 0.01


def test_fence_guard_in_decide_with_dribble_preset_near_wall():
    b = Brain(BLUE, F)
    pw = {**P, "dribble": 1, "wall_margin_m": 0.28, "wall_ball_m": 0.32, "max_vx": 0.75}
    hw = F.width / 2
    res = run(b, lambda t: world(t, (-0.4, hw - 0.22, math.pi / 2), (0.3, hw - 0.1)), 30, pw)
    assert all(c.vx * math.sin(math.pi / 2) < 0.2 for c, _ in res[5:])
    assert res[-1][1].get("fence") == 1


def test_keeper_commits_later_with_a_smaller_gk_commit():
    """Owner Dec 3 (keeper too good in open play): gk_commit scales the distances between which the keeper slides
    from the middle onto the ball's line (2.2 m -> 1.0 m). With the play preset's 0.7 (1.54 m -> 0.7 m) it still holds
    the middle for a still ball 1.6 m out, is partly over at 1.1 m, and is fully on the ball's line at 0.7 m exactly
    as before; with 1 it is already well over at 1.6 m. Both teams, both sides."""
    import json
    from pathlib import Path
    assert DEFAULTS["gk_commit"] == 1.0 and (TUNE["gk_far_m"], TUNE["gk_near_m"]) == (2.2, 1.0)   # base unchanged
    preset = json.loads((Path(__file__).resolve().parents[1] / "config" / "presets" / "play.json").read_text())
    late = dict(gk_commit=preset["gk_commit"])
    assert late == dict(gk_commit=0.7) and preset["gk_lag_s"] == 0.6
    for cfg in (BLUE, RED):
        b = Brain(cfg, WF)
        s = 1.0 if b.own_x > 0 else -1.0
        for sy in (1.0, -1.0):
            def y(d, **kw):   # the guard point's y (toward the ball's side) for a still ball d from our goal centre
                q = {**P, "gk_asym_m": 0.0, **kw}
                B = (b.own_x - s * d * math.cos(0.5), sy * d * math.sin(0.5))
                G, shot = b._gk_target(B, (0.0, 0.0), b.own_x - s * q["goalie_dist"], 0.0, 0.0, q)
                assert not shot and abs(G[1]) <= WF.goal_width / 2 - q["gk_edge_m"] + 1e-9
                return sy * G[1]
            assert abs(y(1.6, **late)) < 1e-9 and y(1.6) > 0.1       # holds the middle; before: over
            assert 0.0 < y(1.1, **late) < y(1.1) - 0.05                                  # partly over, less than before
            assert abs(y(0.7, **late) - y(0.7)) < 1e-9 and y(0.7) > 0.1             # close in: the same full cover
            assert abs(y(1.6, gk_commit=0.0)) < 1e-9                 # 0: no crash, never slides


def test_gk_track_holds_the_middle_still_and_aligns_with_a_near_ball():
    q = {**P, "role_mode": "defend", "gk_track": 1, "guard_line_m": 0.2, "gk_near_m": 1.0, "gk_far_m": 2.2}
    gx = -WF.length / 2 + q["goalie_dist"]
    for yaw in (math.pi / 2, -math.pi / 2):  # facing +y (forward = +y) or -y
        ys = []
        b = Brain(BLUE, WF)
        mid = -math.copysign(q["gk_asym_m"], math.sin(yaw))
        for i in range(90):  # 3 s, ball far upfield and still: a still point (no shuffle) near the middle
            t = i / 30       # moved gk_asym_m toward the backward (slower) side
            _, d = b.decide(world(t, (gx, mid, yaw), (1.2, 0.8)), q)
            assert d["phase"] == "guard"
            ys.append(d["target"][1])
        assert max(abs(y - mid) for y in ys) < 1e-6
    b = Brain(BLUE, WF)
    _, d = b.decide(world(0.0, (gx, 0.0, math.pi / 2), (gx + 0.6, 0.3)), q)  # ball close: on the ball-goal line
    assert abs(d["target"][1] - 0.3 * q["gk_line_min"]) < 0.02   # (not its y: Nov 29)
    _, d = b.decide(world(0.05, (gx, 0.0, math.pi / 2), (gx - 0.1, 0.3)), q)  # beside the post: its y
    assert abs(d["target"][1] - 0.3) < 0.02
    _, d = b.decide(world(0.1, (gx, 0.0, math.pi / 2), (gx + 0.1, 0.9)), q)  # clamped to the mouth less the edge
    assert abs(d["target"][1] - (WF.goal_width / 2 - q["gk_edge_m"])) < 1e-6


def test_gk_track_follows_a_shot_to_its_crossing_point():
    q = {**P, "role_mode": "defend", "gk_track": 1, "goalie_dist": 0.25}
    gx = -WF.length / 2 + q["goalie_dist"]
    b = Brain(BLUE, WF)
    w = World(0.0, Ball(0.5, 0.0, -1.5, -0.3, 0.0), {"blue": RobotObs("blue", Pose(gx, 0.0, math.pi / 2), 0.0)})
    _, d = b.decide(w, q)
    T, y = b._arrival((0.5, 0.0), (-1.5, -0.3), gx, q)
    ty = d["target"][1]
    assert T < 3 and ty * y > 0 and 0.2 * abs(y) < abs(ty) < 0.8 * abs(y)  # far, coming: part of the way
    w = World(0.1, Ball(-0.6, -0.2, -1.5, -0.3, 0.1), {"blue": RobotObs("blue", Pose(gx, 0.0, math.pi / 2), 0.1)})
    _, d = b.decide(w, q)
    T, y = b._arrival((-0.6, -0.2), (-1.5, -0.3), gx, q)
    assert T < 0.8 and abs(d["target"][1] - y) < 0.02  # about to arrive: aligned with the crossing


def test_post_wall_stops_sliding_into_the_end_fence_beside_the_post():
    b = Brain(BLUE, WF)
    pw = {**P, "max_vx": 0.75, "max_vy": 0.3}
    deep = Pose(-WF.length / 2 + 0.1, 0.5, math.pi / 2)  # deep in the own mouth, walking toward the post
    cmd, hit = b._fence_guard(deep, Cmd(0.6, 0.0, 0.0, "x"), pw)
    px, py = -WF.length / 2 - deep.x, WF.goal_width / 2 - deep.y   # toward the post
    wx, wy = -cmd.vy, cmd.vx                                       # world velocity (yaw +90 deg)
    assert hit and wx * px + wy * py <= 1e-9   # slides round the post, never toward it


# ---------------------------------------------------------------- 1v1 Coach
COACH = P


def world2(t, blue, red, ball=(0.0, 0.0), bv=(0.0, 0.0)):
    return World(t, Ball(ball[0], ball[1], bv[0], bv[1], t),
                 {"blue": RobotObs("blue", Pose(*blue), t), "red": RobotObs("red", Pose(*red), t)})


def test_coach_needs_two_tracked_robots_and_a_ball():
    a, b = Brain(BLUE, WF), Brain(RED, WF)
    c = Coach({"blue": a, "red": b}, WF)
    assert c.update(world(0.0, (-0.8, 0.3, 0.2), (0.1, -0.2)), P) == {}                       # one robot: no coach
    assert c.update(world(0.0, (-0.8, 0.3, 0.2), None, other=(0.9, 0.1, math.pi)), P) == {}   # no ball
    out = c.update(world(0.0, (-0.8, 0.3, 0.2), (0.1, -0.2), other=(0.9, 0.1, math.pi)), P)
    assert set(out) == {"blue", "red"} and all("coach_task" in o for o in out.values())


def test_coach_possession_needs_dwell_and_goes_through_loose():
    c = Coach({"blue": Brain(BLUE, WF), "red": Brain(RED, WF)}, WF)
    near_b, near_r, far = Pose(-0.33, 0.0, 0.0), Pose(0.33, 0.0, math.pi), Pose(1.0, 0.8, math.pi)
    poss = [c.possession(i / 30, {"blue": near_b, "red": far}, (0.0, 0.0), (0.0, 0.0), COACH) for i in range(12)]
    assert poss[0] == "loose" and poss[-1] == "blue"  # gained after 0.3 s
    t0 = 12 / 30
    seq = [c.possession(t0 + i / 30, {"blue": far, "red": near_r}, (0.0, 0.0), (0.0, 0.0), COACH) for i in range(30)]
    assert "red" in seq and seq[seq.index("red") - 1] == "loose"  # never blue -> red directly
    i_l, i_r = seq.index("loose"), seq.index("red")
    assert (i_r - i_l) / 30 >= COACH["poss_dwell_s"] - 0.04 and c.changes == 2


def test_coach_one_robot_goes_for_the_ball_the_other_shadows_goal_side():
    bb, rb = Brain(BLUE, WF), Brain(RED, WF)
    c = Coach({"blue": bb, "red": rb}, WF)
    out = c.update(world2(0.0, (-0.7, 0.0, 0.0), (0.7, 0.0, math.pi)), COACH)  # kickoff tie: exactly one attacks
    tasks = sorted(o["coach_task"] for o in out.values())
    assert tasks[0] == "attack" and tasks[1] == "defend"
    out = c.update(world2(0.1, (-0.3, 0.0, 0.0), (1.2, 0.6, math.pi), ball=(0.6, 0.0)), COACH)
    assert out["blue"]["coach_task"] == "attack" and out["red"]["coach_task"] == "defend"
    J, on_line = rb._shadow((0.6, 0.0), COACH)  # 0.75 m goal-side on the ball -> red goal line
    assert not on_line and abs(J[0] - (0.6 + COACH["jockey_m"])) < 1e-6
    J, on_line = rb._shadow((WF.length / 2 - 0.8, 0.2), COACH)  # within 1 m of the goal line: the keeper
    assert on_line and abs(J[0] - (WF.length / 2 - COACH["goalie_dist"])) < 1e-6


def test_an_occluded_robot_stays_in_the_coach_plan_but_never_attacks():
    """Keeper's tag hidden under the goal frame (its brain stopped): the Coach keeps the 1v1 plan with it as the
    other player (the attacker keeps its task, blind-goal hold included), but only a robot that sees itself plays the
    ball, even from the keeper's own possession. Unseen for opp_keep_s: off the field, no Coach."""
    c = Coach({"blue": Brain(BLUE, WF), "red": Brain(RED, WF)}, WF)

    def w(t, red_t, red=(0.40, 0.0, math.pi)):
        return World(t, Ball(0.18, 0.0, 0.0, 0.0, t), {"blue": RobotObs("blue", Pose(-0.9, 0.3, 0.0), t),
                                                        "red": RobotObs("red", Pose(*red), red_t)})
    t = 0.0
    for _ in range(20):                                # red right on the ball: red owns it and attacks
        out = c.update(w(t, t, (0.18 + 0.30, 0.0, math.pi)), P)
        t += 1 / 30
    assert c.poss == "red" and out["red"]["coach_task"] == "attack"
    lost = t - 0.1                                     # red's tag hidden from here on
    for _ in range(45):                                # 1.5 s: past pose_stale_s (its brain has stopped)
        out = c.update(w(t, lost, (0.18 + 0.30, 0.0, math.pi)), P)
        t += 1 / 30
    assert set(out) == {"blue", "red"} and out["blue"]["coach_task"] == "attack" and out["red"]["coach_task"] == "defend"
    assert c.poss != "red"
    assert c.update(w(lost + P["opp_keep_s"] + 0.1, lost), P) == {}   # gone: each brain alone


def test_eye_carries_a_lost_robot_as_long_as_its_longest_consumer():
    from fc import eye
    assert eye.KEEP_ROBOT_S >= max(TUNE["opp_keep_s"], TUNE["pose_stale_s"], TUNE["occl_pose_s"])


def test_goto_walks_keep_the_fence_and_robot_guards():
    """Kickoff / warm-up / celebrate walks use goto: the same guards as play (Dec 1 review: goto returned first)."""
    goto = {**P, "role_mode": "goto", "max_vx": 0.35, "goto_x": 0.6, "goto_y": 0.0}
    res = run(Brain(BLUE, WF), lambda t: World(t, None, {"blue": RobotObs("blue", Pose(-0.6, 0.0, 0.0), t)}), 30, goto)
    assert abs(res[-1][0].vx - 0.35) < 1e-9 and "fence" not in res[-1][1]   # nothing in the way: the walk speed
    b, calls = Brain(BLUE, WF), []
    b._opp_guard = lambda pose, w, others, p, vel=None, ball=None: calls.append(len(others)) or Cmd(0.0, w.vy, w.wz, w.tag)
    res = run(b, lambda t: world(t, (-0.6, 0.0, 0.0), ball=None, other=(-0.15, 0.0, math.pi)), 5, goto)
    assert calls == [1] * 5 and all(c.vx == 0.0 for c, _ in res)   # the robot guard has the last word
    hw = WF.width / 2   # walking at the side fence (target beyond it), from inside the margin: braked to a crawl
    res = run(Brain(BLUE, WF), lambda t: World(t, None, {"blue": RobotObs("blue", Pose(0.0, hw - 0.19, math.pi / 2), t)}),
              30, {**goto, "goto_x": 0.0, "goto_y": hw + 0.5})
    assert res[-1][1].get("fence") == 1 and all(c.vx < 0.05 for c, _ in res)


def test_coach_shadow_jockeys_facing_the_ball_and_reports_debug():
    b = Brain(RED, WF)
    q = {**COACH, "coach_task": "defend", "coach_why": "goal-side", "coach_adv": -0.8, "coach_poss": "blue"}
    J, _ = b._shadow((0.2, 0.3), q)
    _, d = b.decide(World(0.0, Ball(0.2, 0.3, 0, 0, 0.0), {"red": RobotObs("red", Pose(J[0], J[1], math.pi), 0.0),
                                                           "blue": RobotObs("blue", Pose(-0.2, 0.3, 0.0), 0.0)}), q)
    assert d["role"] == "defend" and d["phase"] == "jockey" and d["task"] == "defend"
    assert d["possession"] == "blue" and d["intent"] == "goal-side" and len(d["shadow"]) == 2


def test_jockey_heading_has_hysteresis_no_turn_bursts_on_tag_noise():
    """Floor run 20261202T105229Z: the standing defender started a minimum-wz turn and dropped it again within 0.3 s,
    34 times in 243 s (a 10 deg deadband with one threshold). Now it turns above 10 deg off the ball and lets go
    below 5: with 1 deg of yaw noise a robot 7 deg off does not turn, and one on the 10 deg edge or 25 deg off
    starts once and keeps turning (the pose here never moves)."""
    import random
    rnd = random.Random(5)
    q = {**COACH, "coach_task": "defend", "goto_db_deg": 6.0}
    for off_deg, turns in ((7.0, False), (10.0, True), (25.0, True)):
        b = Brain(BLUE, WF)
        B = (0.5, 0.3)
        J, _ = b._shadow(B, q)
        yaw = math.atan2(B[1] - J[1], B[0] - J[0]) - math.radians(off_deg)
        wz = []
        for i in range(90):
            t = i / 30
            w = World(t, Ball(B[0], B[1], 0, 0, t), {
                "blue": RobotObs("blue", Pose(J[0], J[1], yaw + math.radians(rnd.gauss(0, 1.0))), t),
                "red": RobotObs("red", Pose(1.0, 0.5, 3.0), t)})
            c, d = b.decide(w, q)
            b.sent(c)
            assert d["phase"] == "jockey"
            wz.append(c.wz)
        on = [x != 0.0 for x in wz]
        assert sum(a != z for a, z in zip(on, on[1:])) <= 1 and any(on) == turns, off_deg
        assert not [x for x in wz if 0.0 < abs(x) < TUNE["wz_floor"] - 1e-9]


def test_dribble_line_heading_does_not_twitch_at_its_own_deadband():
    """Carrying the ball in line mode the heading law has its own deadband (dribble_db_deg 7: wz 0 below it) and then
    passes through _head_db, whose latch let go only below goto_db_deg 6: after one real turn, an error hovering at
    7 deg (tag noise) sent wz_floor, 0, wz_floor, ... every tick (floor: 2-4 weak turn bursts a minute of carrying).
    A law whose own wz is 0 drops the latch: one turn above 12 deg, off once below 7, off until 12 again."""
    q = {**COACH, "coach_task": "attack", "goto_db_deg": 6.0, "dribble_side_m": 0.0, "max_vx": 0.8}
    assert TUNE["dribble_db_deg"] > q["goto_db_deg"]   # the two bands this test is about
    b = Brain(BLUE, WF)
    degs = [14.0] * 6 + [7.3, 6.7] * 27 + [14.0] * 3 + [3.0] * 8   # a real turn, the hover, a real turn again, done
    wz = []
    for i, deg in enumerate(degs):
        t = i / 30
        w = World(t, Ball(0.0, 0.0, 0.3, 0.0, t), {"blue": RobotObs("blue", Pose(-0.32, 0.0, -math.radians(deg)), t)})
        c, d = b.decide(w, q)
        b.sent(c)
        assert d["phase"] == "dr_carry" and b.dr_line
        wz.append(c.wz)
    on = [x != 0.0 for x in wz]
    assert all(on[:6]) and all(on[60:63]) and not any(on[-4:])           # both real turns turn, then let go
    assert sum(a != z for a, z in zip(on[6:60], on[7:60])) <= 1, wz      # the hover: at most the one let-go (was 53)
    assert not [x for x in wz if 0.0 < abs(x) < TUNE["wz_floor"] - 1e-9]


def test_opp_guard_brakes_before_the_other_robot():
    b = Brain(BLUE, WF)
    q = {**COACH, "coach_task": "defend", "aggression": 0.0}
    want = Cmd(0.6, 0.0, 0.0)
    far = b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(1.5, 0.0, 0.0)], q)
    near = b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(0.46, 0.0, 0.0)], q)
    side = b._opp_guard(Pose(0.0, 0.0, 0.0), Cmd(0.0, 0.3, 0.0), [Pose(0.40, 0.0, 0.0)], q)
    assert far.vx == 0.6 and near.vx < 0.15 and abs(side.vy - 0.3) < 1e-9  # passing sideways is not braked
    # owner, Dec 1: bodies opp_gap_m (6 cm) apart in every role, no creeping on at the stop line
    floor = 2 * WF.robot_radius + DEFAULTS["opp_gap_m"]
    for task in ("attack", "defend"):
        for role in ("attack", "defend"):
            b.role = role
            g = b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(floor, 0.0, 0.0)], {**q, "coach_task": task, "aggression": 1.0})
            assert g.vx <= 1e-9, (task, role, g)
    b.role = "defend"   # a keeper (no task) guarding: braked as well
    assert b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(floor, 0.0, 0.0)], P).vx <= 1e-9


def test_one_v_one_holds_at_a_goal_while_the_tag_or_ball_is_hidden():
    """Dec 1 floor: tags and the ball drop out under the goal frame; at a goal the 1v1 brain holds (ramped stop)."""
    hl = WF.length / 2
    q = {**P, **TASK, "role_mode": "attack", "max_vx": 0.8}
    b = Brain(BLUE, WF)
    b.out, b.last_t = Cmd(0.5, 0.0, 0.0), 0.95
    _c, d = b.decide(world(1.0, (hl - 0.4, 0.1, 0.0), ball=(hl - 0.15, 0.1), me_t=0.6), q)   # own tag 0.4 s old
    assert d.get("blind") == "goal"
    b = Brain(BLUE, WF)
    _c, d = b.decide(world(1.0, (0.0, 0.1, 0.0), ball=(0.3, 0.1), me_t=0.6), q)                 # mid-field: plays on
    assert "blind" not in d


def test_blind_goal_hold_ignores_a_late_whole_frame():
    """Dec 2 floor: camera frames 0.25 s old (p50), 0.38 s (p90); 81 % of the blind-goal holds came on late whole
    frames (every tag and the ball equally old) and stopped the robots near both goals. Hidden = older than the newest
    fix in the frame by pose_turn_s, or the whole frame older than blind_goal_s (a camera stall)."""
    hl = WF.length / 2
    q = {**P, **TASK, "role_mode": "attack", "max_vx": 0.8}

    def at_goal(t, me_t, ball_t, other_t):
        return World(t, Ball(hl - 0.15, 0.1, 0.0, 0.0, ball_t),
                     {"blue": RobotObs("blue", Pose(hl - 0.4, 0.1, 0.0), me_t),
                      "red": RobotObs("red", Pose(-1.0, -0.8, 0.0), other_t)})
    cases = (((0.6, 0.6, 0.6), False),     # late whole frame, 0.4 s: latency, plays on
             ((0.6, 1.0, 1.0), True),      # own tag 0.4 s behind the ball and the other robot: hidden
             ((1.0, 0.6, 1.0), True),      # ball 0.4 s behind: hidden
             ((0.85, 0.85, 1.0), False),   # both 0.15 s behind the other robot: not yet
             ((0.35, 0.35, 0.35), True))   # whole frame 0.65 s old: a camera stall
    for (me_t, ball_t, other_t), held in cases:
        b = Brain(BLUE, WF)
        b.out, b.last_t = Cmd(0.5, 0.0, 0.0), 0.95
        _c, d = b.decide(at_goal(1.0, me_t, ball_t, other_t), q)
        assert (d.get("blind") == "goal") == held, (me_t, ball_t, other_t, d.get("blind"))
    assert TUNE["blind_goal_s"] > 0.57   # above the floor's p99 frame age


def test_blind_walk_stops_after_blind_max_m_in_every_mode():
    """Own tag hidden: the dead-reckoned walk since the last fix is bounded by distance (blind_max_m), not only by
    time, in every mode (vs a human, with a Coach task, goto); stopped until a newer fix."""
    goto = {"role_mode": "goto", "goto_x": 1.2, "goto_y": 0.0}
    for extra in ({}, TASK, goto):
        for v, stops in ((1.4, True), (0.5, False)):    # 0.9 s blind: 1.26 m vs 0.45 m walked
            b = Brain(BLUE, WF)
            b.hist = [(i / 30, v, 0.0, 0.0) for i in range(60)]
            b.out, b.last_t = Cmd(v, 0.0, 0.0), 59 / 30
            q = {**P, **extra, "max_vx": 1.5}
            cmd, dbg = b.decide(world(2.0, (-1.0, 0.0, 0.0), ball=(0.6, 0.0), me_t=1.1), q)
            assert (dbg["phase"] == "pose_stale") == stops, (extra, v, dbg)
            if stops:   # ramped down (an ordinary stop), not stepped to zero
                assert cmd.tag == "pose_stale" and 0.0 < cmd.vx < v and dbg["blind"] == 1
                _, dbg = b.decide(world(2.05, (-1.0, 0.0, 0.0), ball=(0.6, 0.0), me_t=1.1), q)
                assert dbg["phase"] == "pose_stale"          # the same old fix: stays stopped
                _, dbg = b.decide(world(2.1, (0.2, 0.0, 0.0), ball=(0.6, 0.0)), q)
                assert dbg["phase"] != "pose_stale"          # a new fix: plays again


def test_opp_guard_runs_without_a_coach_task_and_sees_closing_speed():
    b = Brain(BLUE, WF)
    want = Cmd(0.6, 0.0, 0.0)
    near = b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(0.6, 0.0, 0.0)], P)   # no coach_task key at all
    assert near.vx < 0.6
    coming = b._opp_guard(Pose(0.0, 0.0, 0.0), want, [Pose(0.6, 0.0, 0.0)], P, [(-0.4, 0.0)])
    assert coming.vx < near.vx - 0.2                    # the other robot walking at us: brake for the closing speed
    # decide: the guard runs whenever another robot is tracked (the Coach gives {} on a stale tag / unseen ball)
    calls = []
    b._opp_guard = lambda pose, w, others, p, vel=None, ball=None: calls.append(len(others)) or w
    b.decide(world(0.0, (-0.6, 0.0, 0.0), ball=(0.3, 0.0), other=(0.0, 0.0, math.pi)), P)
    assert calls == [1]
    # a lost robot stops itself within blind_max_m: it stays an obstacle up to opp_keep_s, rolled by its velocity
    m = Brain(BLUE, WF)
    m._movers(World(0.0, None, {"red": RobotObs("red", Pose(0.0, 0.0, 0.0), 0.0)}), 0.0, P)
    poses, vels = m._movers(World(0.1, None, {"red": RobotObs("red", Pose(0.05, 0.0, 0.0), 0.1)}), 0.1, P)
    assert 0.1 < vels[0][0] < 0.5 and abs(poses[0].x - 0.05) < 1e-9
    poses, vels = m._movers(World(0.5, None, {"red": RobotObs("red", Pose(0.05, 0.0, 0.0), 0.1)}), 0.5, P)
    assert vels[0][0] > 0.1                             # fix 0.4 s old: still moving as last seen
    poses, vels = m._movers(World(2.5, None, {"red": RobotObs("red", Pose(0.05, 0.0, 0.0), 0.1)}), 2.5, P)
    assert len(poses) == 1 and poses[0].x > 0.05      # lost for 2.4 s (> pose_stale_s): still guarded
    assert vels == [(0.0, 0.0)]                         # ...as a standing obstacle: a lost robot stops itself
    b = Brain(BLUE, WF)                                 # so it no longer brakes us far away for a phantom closing speed
    far = b._opp_guard(Pose(-0.7, 0.0, 0.0), Cmd(0.5, 0.0, 0.0), poses, P, vels)
    assert far.vx == 0.5 > b._opp_guard(Pose(-0.7, 0.0, 0.0), Cmd(0.5, 0.0, 0.0), poses, P, [(-0.4, 0.0)]).vx + 0.1
    assert m._movers(World(5.0, None, {"red": RobotObs("red", Pose(0.05, 0.0, 0.0), 0.1)}), 5.0, P)[0] == []


# ---- tilt throttle (ack IMU tilt held high -> zero translation) ---------------------------------------------
def _feed(thr, series, dt=1 / 30, age=0.02):
    """series: tilt per 30 Hz ack; returns the active flag after each."""
    out, t = [], 100.0
    for v in series:
        t += dt
        out.append(thr.update(t, v, age))
    return out


def test_tilt_throttle_ignores_normal_play_spikes():
    from fc.brain import TiltThrottle
    # worst normal-play events in the physics sim at max_vx 1.0: 51 deg peak, > 25 deg for 0.35 s, recovered
    assert not any(_feed(TiltThrottle(), [5] * 30 + [30, 40, 51, 45, 38, 33, 30, 28, 27, 26, 26] + [8] * 30))
    # repeated sub-hold spikes with short dips do not add up
    assert not any(_feed(TiltThrottle(), ([28] * 12 + [10] * 2) * 6))
    # stale acks (Wi-Fi gap) are no evidence: never start it
    assert not any(_feed(TiltThrottle(), [60] * 40, age=1.0))
    assert not any(_feed(TiltThrottle(), [None, float("nan"), "x", True] * 10))


def test_tilt_throttle_catches_a_robot_going_over_and_releases_when_upright():
    from fc.brain import TILT_STOP_HOLD_S, Cmd, TiltThrottle
    thr = TiltThrottle()
    # 20261128T065952Z-step: 39 deg at t=2.66, 78 at 3.19 while vx kept ramping to 1.4
    act = _feed(thr, [3] * 10 + [39, 45, 52, 60, 66, 70, 74, 78, 78, 78, 78, 78, 78, 78, 78, 78, 78])
    first = act.index(True)
    assert abs(first - 10 - TILT_STOP_HOLD_S * 30) <= 1                                 # ~0.5 s of acks above 25
    assert thr.apply(Cmd(1.2, 0.1, 0.4, "carry")) == Cmd(0.0, 0.0, 0.4, "tilt")         # translation zero, wz kept
    assert thr.apply(Cmd(0.0, 0.0, 0.3, "x")).tag == "x"
    assert _feed(thr, [70] * 5, age=2.0)[-1] is True                                      # stale: stays on
    rec = _feed(thr, [10] * 20)
    assert rec[:14] == [True] * 14 and rec[-1] is False                                   # 0.5 s upright -> off
    assert thr.apply(Cmd(1.2, 0.0, 0.0, "carry")).vx == 1.2


SOFT = {**P, "max_vx": 0.8, "max_wz": 1.2, "accel_vx": 0.8, "decel_vx": 1.2, "accel_wz": 1.5, "decel_wz": 1.5}


def _shaped(q, start, cmds, dt=1 / 30):
    out, prev = [], start
    for c in cmds:
        prev = shape(c, prev, dt, q)
        out.append(prev)
    return out


def test_shape_caps_the_centripetal_acceleration_by_slowing_first():
    """Nov 30 floor: the falls came in fast yaw swings at speed. A hard turn wanted at 0.8 m/s slows vx (at decel_vx)
    while wz waits; |vx wz| never passes max_alat and no axis jumps."""
    q, dt, ac = SOFT, 1 / 30, DEFAULTS["max_alat"]
    seq = _shaped(q, Cmd(0.8, 0, 0), [Cmd(0.8, 0, 1.2)] * 90)
    prev = Cmd(0.8, 0, 0)
    for c in seq:
        assert abs(c.vx * c.wz) <= ac + 1e-9
        assert abs(c.vx - prev.vx) <= q["decel_vx"] * dt + 1e-9 and abs(c.wz - prev.wz) <= max(q["accel_wz"] * dt, TUNE["wz_min"]) + 1e-9
        prev = c
    assert abs(seq[-1].vx - ac / 1.2) < 1e-6 and abs(seq[-1].wz - 1.2) < 1e-6  # settles on the turn, slower
    assert abs(seq[0].vx - (0.8 - q["decel_vx"] * dt)) < 1e-9  # braking starts on the first tick
    # turning already: no speed-up past max_alat / |wz|, and the cap is off at max_alat 0
    assert shape(Cmd(0.8, 0, 1.2), Cmd(0.3, 0, 1.2), dt, q).vx <= ac / 1.2 + 1e-9
    assert abs(shape(Cmd(0.8, 0, 1.2), Cmd(0.8, 0, 1.2), dt, {**q, "max_alat": 0.0}).vx - 0.8) < 1e-9
    # backward too
    assert abs(shape(Cmd(-0.3, 0, 1.2), Cmd(-0.3, 0, 1.2), dt, q).vx * 1.2) <= ac + 1e-9


def test_shape_reversals_pass_zero_at_the_decel_rate():
    q, dt = SOFT, 1 / 30
    seq = _shaped(q, Cmd(0.8, 0, 0), [Cmd(-0.3, 0, 0)] * 60)
    first_back = next(i for i, c in enumerate(seq) if c.vx < 0)
    assert (first_back + 1) * dt >= 0.8 / q["decel_vx"] - 1e-9  # 0.67 s to zero, not a jump
    assert all(abs(b.vx - a.vx) <= q["decel_vx"] * dt + 1e-9 for a, b in zip(seq, seq[1:]))
    seq = _shaped(q, Cmd(0, 0, 1.2), [Cmd(0, 0, -1.2)] * 60)
    assert all(abs(b.wz - a.wz) <= q["decel_wz"] * dt + TUNE["wz_min"] + 1e-9 for a, b in zip(seq, seq[1:]))  # + deadband
    assert sum(c.wz > 0 for c in seq) >= int((1.2 - TUNE["wz_min"]) / q["decel_wz"] / dt) - 1
    # every zero ramps at decel (only the app's emergency stops bypass shape)
    assert abs(shape(Cmd(0, 0, 0), Cmd(0.8, 0, 0.3), dt, q).vx - (0.8 - q["decel_vx"] * dt)) < 1e-9
    seq = _shaped(q, Cmd(0.8, 0, 0.3), [Cmd.stop("stale")] * 30)
    assert seq[-1] == Cmd.stop("stale") and all(a.vx - b.vx <= q["decel_vx"] * dt + 1e-9 for a, b in zip(seq, seq[1:]))


def test_stale_pose_decays_the_turn_and_never_speeds_up():
    """Nov 30 floor: the brain ramped wz -0.8 -> +1.63 on a 1-s-old pose (link gap). Past pose_turn_s the turn decays
    toward 0 at decel_wz and vx holds or slows."""
    q = {**SOFT, "role_mode": "attack"}
    b = Brain(BLUE, F)
    for i in range(45):  # fresh pose, ball off to the left: walking and turning
        cmd, _ = b.decide(world(i / 30, (-0.8, -0.4, 0.0), ball=(0.3, 0.5)), q)
    assert cmd.wz > 0.3
    t0, prev = 44 / 30, cmd
    for i in range(1, 24):  # the same old fix for 0.77 s; the ball swings to the other side
        t = t0 + i / 30
        cmd, _ = b.decide(world(t, (-0.8, -0.4, 0.0), ball=(0.3, -0.9), me_t=t0), q)
        if t - t0 > TUNE["pose_turn_s"] + 1e-6:
            assert 0.0 <= cmd.wz <= prev.wz + 1e-9 and abs(cmd.vx) <= abs(prev.vx) + 1e-9
        prev = cmd
    assert cmd.wz < 0.3


def test_small_vx_reversal_hold_flag_and_guards_only_slow():
    """vx_reversal_hold_s (off by default): a small forward <-> backward change waits at zero; the other-robot guard
    never turns a forward command into a backward one."""
    assert TUNE["vx_reversal_hold_s"] == 0.0
    q = {**P, "max_vx": 0.8, "accel_vx": 5.0, "decel_vx": 5.0, "vx_reversal_hold_s": 0.4}
    b = Brain(BLUE, F)
    b.out = Cmd(0.15, 0.0, 0.0)
    b._smooth(Cmd(0.15, 0.0, 0.0), 1 / 30, q, 0.0)
    out = [b._smooth(Cmd(-0.1, 0.0, 0.0), 1 / 30, q, i / 30).vx for i in range(1, 20)]
    assert all(v >= 0.0 for v in out[:11]) and out[-1] < 0.0   # zero for ~0.4 s, then backward
    b = Brain(BLUE, F)
    b.out = Cmd(0.15, 0.0, 0.0)
    b._smooth(Cmd(0.15, 0.0, 0.0), 1 / 30, q, 0.0)
    assert b._smooth(Cmd(-0.3, 0.0, 0.0), 1 / 30, q, 1 / 30).vx < 0.0   # a big reversal is not held
    g = b._opp_guard(Pose(0.0, 0.0, 0.5), Cmd(0.3, 0.1, 0.0), [Pose(0.4, 0.0, 0.0)], {**P, **TASK})
    assert 0.0 <= g.vx <= 0.3


def test_defender_hold_is_calm_in_a_deadband_and_sharp_for_a_shot():
    """Dec 1 floor: the shadow / keeper hold chattered (gain 6, no deadband, sway / shuffle). Now k_hold outside
    hold_db_m; a shot coming: k_goalie. At rest it starts only once the error asks for hold_vmin; moving it never
    asks for less and stops inside the deadband (two thresholds: the resting place is not on the on / off step)."""
    b = Brain(BLUE, WF)
    start = TUNE["hold_db_m"] + TUNE["hold_vmin"] / TUNE["k_hold"]
    assert b._hold(TUNE["hold_db_m"], 0.0, False, P) == (0.0, 0.0)
    assert b._hold(start - 0.005, 0.0, False, P) == (0.0, 0.0)   # at rest, under the walker's minimum speed: 0
    vx, _ = b._hold(0.16, 0.0, False, P)
    assert abs(vx - TUNE["k_hold"] * (0.16 - TUNE["hold_db_m"])) < 1e-9
    assert b._hold(start - 0.005, 0.0, False, P)[0] == TUNE["hold_vmin"]   # moving: on, at the minimum speed ...
    assert b._hold(TUNE["hold_db_m"] - 0.001, 0.0, False, P) == (0.0, 0.0)  # ... until inside the deadband
    assert b._hold(start - 0.005, 0.0, False, P) == (0.0, 0.0)   # and at rest again below the start threshold
    assert TUNE["k_hold"] * 0.3 <= 0.6   # gain x worst-case loop delay (camera 0.15 + walker 0.15 s)
    assert b._hold(0.05, 0.0, True, P)[0] == TUNE["k_goalie"] * 0.05


def test_defender_hold_does_not_chatter_at_its_resting_place():
    """Floor runs 20261202T090914Z / T105229Z: the jockeying defender's command flipped (0.02, 0.017, 0) <-> (0, 0, 0)
    on alternate ticks, 37-89 bursts a match. One threshold switched the hold on and off, the robot came to rest on
    it, and the hold error counts our own last command (act_lag_s ahead), so the command switched itself off and
    on again. A robot standing where the old hold stopped it, tag noise 2 mm: it stays at rest."""
    import random
    rnd = random.Random(3)
    q = {**COACH, "coach_task": "defend"}
    for off in (0.079, 0.081, 0.083):
        b = Brain(BLUE, WF)
        B = (0.5, 0.3)
        J, on_line = b._shadow(B, q)
        yaw = math.atan2(B[1] - J[1], B[0] - J[0])
        x, y = J[0] - off * math.cos(yaw + 0.7), J[1] - off * math.sin(yaw + 0.7)
        go = []
        for i in range(150):
            t = i / 30
            w = World(t, Ball(B[0], B[1], 0, 0, t), {
                "blue": RobotObs("blue", Pose(x + rnd.gauss(0, 0.002), y + rnd.gauss(0, 0.002), yaw), t),
                "red": RobotObs("red", Pose(1.0, 0.5, 3.0), t)})
            c, d = b.decide(w, q)
            b.sent(c)
            assert not on_line and d["phase"] == "jockey"
            go.append(abs(c.vx) + abs(c.vy) + abs(c.wz) > 1e-9)
        assert sum(a != z for a, z in zip(go, go[1:])) <= 2, off


def test_striker_aims_at_the_open_side_away_from_the_keeper():
    """aim_open_m (run 20261202T090914Z: 0-0, every push into the keeper): with a keeper in the attacked mouth the aim
    goes aim_open_m inside the far post, on the side away from it; the side holds until the keeper is aim_switch_m
    over; no keeper (or off): the old aim."""
    q = {**P, **TASK, "aim_open_m": 0.15}
    gx, hw = WF.length / 2, WF.goal_width / 2
    b = Brain(BLUE, WF)
    B = (gx - 0.8, 0.1)
    b._open_side([Pose(gx - 0.25, 0.1, math.pi / 2)], q)       # keeper a bit to +y: aim at the -y post
    assert b.aim_side == -1.0 and b._aim(B, q, 9.9) == (gx, -(hw - 0.15))
    u = b._dr_dir(B, q)
    assert abs(B[1] + u[1] / u[0] * (gx - B[0]) + (hw - 0.15)) < 1e-6   # the dribble pushes through that point
    sw = TUNE["aim_switch_m"]
    for ky, side in ((-0.1, -1.0), (-sw + 0.01, -1.0), (-sw - 0.01, 1.0), (0.1, 1.0), (-0.1, 1.0)):
        b._open_side([Pose(gx - 0.25, ky, math.pi / 2)], q)     # the shuffle never flips it; a clear cross-over does
        assert b.aim_side == side, ky
    b._open_side([Pose(gx - 0.25 - TUNE["aim_gk_m"] - 0.25, 0.1, 0.0)], q)   # out of the mouth: no keeper
    assert b.aim_side == 0.0 and b._aim(B, {**q, "coach_aim_y": 0.3}, 9.9) == (9.9, 0.3)
    b._open_side([], q)
    assert b.aim_side == 0.0 and b._aim(B, q, gx) == (gx, 0.0)   # aim_y_frac 0: the centre, as before
    b._open_side([Pose(gx - 0.25, 0.1, math.pi / 2)], {**q, "aim_open_m": 0.0})
    assert b.aim_side == 0.0                                     # off
    q2 = {**q, "aim_open_m": 0.01}                               # never closer to the post than a ball radius
    b._open_side([Pose(gx - 0.25, 0.1, math.pi / 2)], q2)
    assert b._aim(B, q2, gx)[1] == -(hw - WF.ball_radius)
    # through decide: the striker's push and the push frame aim past the keeper; off: the old centre aim
    for on in (0.15, 0.0):
        b = Brain(BLUE, WF)
        qq = {**q, "aim_open_m": on}
        for i in range(10):
            _, d = b.decide(world(i / 30, (gx - 1.2, 0.1, 0.0), ball=B, other=(gx - 0.25, 0.15, math.pi / 2)), qq)
        assert d["role"] == "attack"
        aim_y = B[1] + d["push"][1] / d["push"][0] * (gx - B[0])
        u, *_ = b._frame(Pose(gx - 1.2, 0.1, 0.0), B, qq)
        if on:
            assert abs(aim_y + (hw - 0.15)) < 0.02 and u[1] < 0
        else:
            assert abs(B[1] + u[1] / u[0] * (gx - B[0])) < 1e-6   # the centre


def test_keeper_positions_on_the_ball_of_gk_lag_s_ago_and_decides_on_the_current_ball():
    """gk_lag_s: the guard-line target follows the ball as it was gk_lag_s ago (a quick change of direction beats
    it); off: no history, the old target. The clear decision stays on the current ball."""
    q = {**P, "role_mode": "defend"}
    gx = -WF.length / 2 + q["goalie_dist"]
    lag = 0.35

    def ball_at(t):     # rolls across in front of the goal at 0.4 m/s
        return Ball(gx + 0.7, -0.5 + 0.4 * t, 0.0, 0.4, t)

    def me(t, yaw=math.pi / 2):
        return {"blue": RobotObs("blue", Pose(gx, 0.0, yaw), t)}

    tg = {}
    for L in (0.0, lag):
        b = Brain(BLUE, WF)
        tg[L] = []
        for i in range(60):
            t = i / 30
            _, d = b.decide(World(t, ball_at(t), me(t)), {**q, "gk_lag_s": L})
            tg[L].append(d["target"][1])
        if L == 0.0:
            assert b.bh == []
        else:   # the keeper's ball is the one of lag ago
            Bg, bvg = b._gk_ball((0.0, 0.0), (0.0, 0.0), t, {**q, "gk_lag_s": L})
            assert abs(Bg[1] - ball_at(t - lag).y) < 0.4 / 30 + 1e-6 and bvg == (0.0, 0.4)
    k = round(lag * 30)
    assert max(abs(tg[lag][i] - tg[0.0][i - k]) for i in range(k + 5, 60)) < 0.01   # the same target, lag later
    assert tg[lag][-1] < tg[0.0][-1] - 0.02
    # a slow ball arriving in the clear zone is cleared at once, whatever the delayed view says
    b = Brain(BLUE, WF)
    ql = {**q, "gk_lag_s": lag}
    for i in range(30):
        b.decide(World(i / 30, Ball(1.0, 0.5, 0.0, 0.0, i / 30), me(i / 30, 0.0)), ql)
    _, d = b.decide(World(1.0, Ball(gx + 0.25, 0.0, -0.05, 0.0, 1.0), me(1.0, 0.0)), ql)
    assert d["phase"].startswith("clear")



def test_shot_fires_only_lined_up_in_range_with_a_clear_path_then_releases():
    """shot_vx: the striker in line mode near the attacked goal, lined up, the ball's path to the goal line clear of
    the keeper's body: through the ball at shot_vx; the ball running ahead or the keeper's floor near: release (stop
    pushing) for shot_hold_s; off: the dribble's own speed, untouched."""
    q = {**P, **TASK, "max_vx": 0.8, "shot_vx": 0.45}
    gx = WF.length / 2
    B, u = (gx - 0.8, 0.0), (1.0, 0.0)
    me = Pose(B[0] - 0.27, 0.0, 0.0)
    clear_k, block_k = Pose(gx - 0.25, 0.35, 0.0), Pose(gx - 0.25, 0.1, 0.0)

    def shot(b=None, pose=me, ball=B, uu=u, herr=0.0, le=0.0, gap=0.0, others=(clear_k,), t=0.0, qq=q):
        b = b or Brain(BLUE, WF)
        b.dr_line, b.dr_bv = True, (0.3, 0.0)
        return b._shot(pose, ball, uu, herr, le, gap, list(others), 0.2, t, qq), b

    v, b = shot()
    assert v == 0.45 and b.shot == 1                                            # fires
    assert shot(qq={**q, "shot_vx": 0.0})[0] == 0.2                             # off: the dribble's speed
    assert shot(herr=math.radians(TUNE["shot_deg"] + 2))[0] == 0.2              # heading off
    assert shot(le=TUNE["shot_lat"] + 0.02)[0] == 0.2                           # off the line
    assert shot(ball=(gx - TUNE["shot_range_m"] - 0.1, 0.0))[0] == 0.2          # out of range
    assert shot(others=(block_k,))[0] == 0.2                                    # the keeper covers the path
    assert shot(gap=TUNE["shot_gap_m"] + 0.01)[0] == 0.2                        # not at the ball
    assert shot(uu=unit(0.8, 0.8))[0] == 0.2                                    # the push misses the mouth
    b2 = Brain(BLUE, WF)
    b2.dr_line = False
    assert b2._shot(me, B, u, 0.0, 0.0, 0.0, [clear_k], 0.2, 0.0, q) == 0.2 and b2.shot == 0   # line mode only
    # release: the ball ran ahead -> stop pushing while it rolls, then play on
    _, b = shot()
    assert shot(b, gap=TUNE["shot_gap_m"] + 0.06, t=0.1)[0] == 0.0 and b.shot == 2
    assert shot(b, gap=0.5, t=0.5)[0] == 0.0                                    # the ball still rolling: held
    assert shot(b, gap=0.5, t=0.1 + TUNE["shot_hold_s"] + 0.05)[0] == 0.2 and b.shot == 0
    # release at the keeper's floor + shot_rel_m, even with the ball still on the nose
    _, b = shot()
    d = 2 * WF.robot_radius + P["opp_gap_m"] + TUNE["shot_rel_m"] - 0.01        # just inside the release ring
    near = Pose(me.x + 0.8 * d, me.y + 0.6 * d, 0.0)
    assert shot(b, others=(near,), t=0.1)[0] == 0.0 and b.shot == 2
    # Dec 2 review: another robot already inside the release ring (path still clear): no strike starts, so no
    # strike-one-tick / release-0.3 s loop; the dribble keeps its own speed every tick
    beside = Pose(me.x - 0.6 * d, me.y + 0.8 * d, 0.0)
    b = Brain(BLUE, WF)
    for i in range(30):
        v, b = shot(b, others=(beside,), t=i / 30)
        assert v == 0.2 and b.shot == 0
    v, b = shot(b, others=(clear_k,), t=1.1)                                    # it steps away: the strike starts
    assert v == 0.45 and b.shot == 1


def test_shot_strikes_and_releases_in_decide_and_the_guard_keeps_the_body_gap():
    """Closed loop (ideal walker, the ball kept just ahead of the nose): a striker carrying the ball past a keeper
    whose body is 0.3 m off the ball line strikes, releases, and never comes closer than the guard's floor;
    off: no shot state."""
    gx, rr = WF.length / 2, WF.robot_radius
    K = (gx - 0.35, 0.30)
    floor = 2 * rr + P["opp_gap_m"]
    for on in (0.45, 0.0):
        q = {**P, **TASK, "max_vx": 0.8, "shot_vx": on}
        b = Brain(BLUE, WF)
        x, y, yaw, bx, bvx = gx - 1.1, 0.0, 0.0, gx - 1.1 + 0.27, 0.0
        seen, dmin = set(), 9.0
        for i in range(150):
            t = i / 30
            w = World(t, Ball(bx, 0.0, bvx, 0.0, t),
                      {"blue": RobotObs("blue", Pose(x, y, yaw), t), "red": RobotObs("red", Pose(*K, math.pi / 2), t)})
            cmd, d = b.decide(w, q)
            seen.add(d.get("shot"))
            c, s = math.cos(yaw), math.sin(yaw)
            x, y, yaw = x + (c * cmd.vx - s * cmd.vy) / 30, y + (s * cmd.vx + c * cmd.vy) / 30, yaw + cmd.wz / 30
            nb = max(bx, x + 0.27)
            bvx, bx = (nb - bx) * 30, nb
            dmin = min(dmin, math.hypot(x - K[0], y - K[1]))
        # one control tick of travel at the guard's speeds (0.24 m/s / 30 Hz = 8 mm; Dec 2: the dribble ramp no longer
        # crawls once a guard trims it, so the body reaches the floor at real speed)
        assert dmin > floor - 0.015, dmin
        assert ({"strike", "release"} <= seen) if on else (seen == {None})


def test_end_fence_ball_beside_the_attacked_mouth_is_pushed_along_the_fence_toward_the_mouth():
    """Dec 3 audit: a ball a little off the attacked end fence beside the post was aimed straight at the goal, 30-70
    deg into that fence (pinned). end_along: the push the robot really makes (_dr_dir, after _feasible_dir) runs along
    the fence toward the mouth: parallel where the robot can stand beside the ball, at most 20 deg into the fence for
    a ball touching it, never away from the attacked goal line. Both teams. 0 = the old aim; our own end and the side
    fences are unchanged."""
    gx, hw = WF.length / 2, WF.goal_width / 2
    on = {**P, "end_along": 1.0}
    for cfg, att in ((BLUE, 1.0), (RED, -1.0)):
        b = Brain(cfg, WF)
        assert math.copysign(1.0, b.att_x) == att
        aim = (att * gx, 0.0)
        for sy in (1.0, -1.0):
            for off, into_max in ((WF.ball_radius, 20.0), (0.12, 10.0), (0.16, 0.0), (0.25, 0.0), (0.30, 0.0)):
                B = (att * (gx - off), sy * (hw + 0.15))
                assert b._wall_aim(B, aim, P) is None                         # off: straight at the goal ...
                old = b._dr_dir(B, P)
                assert math.degrees(math.atan2(old[0] * att, -old[1] * sy)) > 25.0   # ... 25+ deg into the fence
                assert b._wall_aim(B, aim, on) == (0.0, -sy)
                u = b._dr_dir(B, on)
                into = math.degrees(math.atan2(u[0] * att, -u[1] * sy))       # + = into the fence, 0 = parallel
                assert -1e-6 <= into <= into_max + 1e-6, (cfg.id, sy, off, into)
                assert u[1] * sy < -0.9 and b._out(B[0] - u[0] * 0.3, B[1] - u[1] * 0.3, on, u) == 0.0
            Bc = (att * (gx - 0.25), sy * (WF.width / 2 - 0.25))   # near the end and the side fence, not yet a corner ball
            uc = b._dr_dir(Bc, on)
            assert uc[1] * sy < 0 and uc[0] * att <= 1e-9           # toward the mouth, never into the corner
            Bo = (-att * (gx - 0.25), sy * (hw + 0.10))            # our own end fence: as before, away from our mouth
            assert b._wall_aim(Bo, aim, on) == b._wall_aim(Bo, aim, P)
            Bs = (0.0, sy * (WF.width / 2 - 0.1))                  # side fence: as before
            assert b._wall_aim(Bs, aim, on) == b._wall_aim(Bs, aim, P)
        assert b._wall_aim((att * (gx - 0.25), 0.3), aim, on) is None   # in front of the mouth: not a fence ball


def test_aim_cone_pushes_a_ball_by_the_post_in_instead_of_across_the_mouth():
    """A ball just in front of the attacked line by a post, the keeper on the other side: the far-side aim was a push
    along the goal line. aim_cone_deg: never more than that angle off straight-in; a ball far out is unchanged."""
    b = Brain(BLUE, WF)
    gx, hw = WF.length / 2, WF.goal_width / 2 - WF.ball_radius
    on = {**P, "aim_open_m": 0.2, "aim_cone_deg": 45.0}
    off = {**on, "aim_cone_deg": 0.0}
    b.aim_side = -1.0                                 # the keeper stands on +y: aim at the -y side
    B = (gx - 0.10, hw)                               # against the +y post, 0.10 m in front of the line
    ax, ay = b._aim(B, off, gx)
    assert ay < 0 and abs(ay - B[1]) > 5 * abs(ax - B[0])        # off: nearly along the goal line
    ax, ay = b._aim(B, on, gx)
    assert abs(abs(ay - B[1]) - abs(ax - B[0])) < 1e-9           # on: 45 deg, the ball crosses the line by the post
    far = (gx - 1.5, 0.3)
    assert b._aim(far, on, gx) == b._aim(far, off, gx)           # far out: the same aim
    out = (gx - 0.4, hw + 0.5)                                    # outside the mouth: measured from its near edge
    assert abs(b._aim(out, on, gx)[1] - (hw - 0.4)) < 1e-9
    b.aim_side = 0.0
    assert abs(b._aim(B, on, gx + 0.3)[1] - (B[1] - 0.4)) < 1e-9  # no keeper (aim at the centre): the same cone

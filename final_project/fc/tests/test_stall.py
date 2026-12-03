"""Stalemate clear (stall_s, Coach._stall, Brain._stall_move), device-free. Run from final_project/: pytest fc/tests -q"""
import math

from fc.brain import DEFAULTS, Brain, Coach, merged
from fc.core import Ball, Cmd, Field, Pose, RobotCfg, RobotObs, World

FLOOR = Field(length=3.25, width=2.87, goal_width=1.27, goal_depth=0.30, ball_radius=0.103, robot_radius=0.18)
BLUE = RobotCfg("blue", "blue", 10, "", "stock")
RED = RobotCfg("red", "red", 11, "", "stock")
ON = merged({"fast_yaw_bias_deg": 0.0, "max_wz": 2.0, "accel_wz": 4.0, "decel_wz": 2.0, "stall_s": 2.0,
             "stall_wz": 2.0})
KEEPER, BALL, STRIKER = (1.52, 0.15, math.pi / 2), (1.25, 0.15), (0.95, 0.15, 0.0)   # red keeps the east goal


def play(q, n, ball=lambda t: BALL, red=KEEPER, blue=STRIKER):
    """Coach + both brains on a still world for n ticks: [(t, tasks, {id: (cmd, dbg)})]."""
    bb, rb = Brain(BLUE, FLOOR), Brain(RED, FLOOR)
    c, out = Coach({"blue": bb, "red": rb}, FLOOR), []
    for i in range(n):
        t = i / 30
        B = ball(t)
        w = World(t, Ball(B[0], B[1], 0.0, 0.0, t), {"blue": RobotObs("blue", Pose(*blue), t),
                                                      "red": RobotObs("red", Pose(*red), t)})
        tasks = c.update(w, q)
        out.append((t, tasks, {k: br.decide(w, {**q, **tasks.get(k, {})}) for k, br in (("blue", bb), ("red", rb))}))
    return out


def test_stalemate_by_a_goal_keeper_spins_the_ball_out_and_the_striker_backs_off():
    assert DEFAULTS["stall_s"] == 0.0   # off by default
    res = play(ON, 105)                  # 3.5 s of nothing moving by the east goal
    first = next(i for i, r in enumerate(res) if r[1]["red"]["coach_task"] == "clear")
    assert abs(res[first][0] - ON["stall_s"]) < 0.1 and res[first][1]["blue"]["coach_task"] == "yield"
    assert all(r[1]["red"]["coach_task"] != "clear" for r in res[:first])
    (rc, rd), (bc, bd) = res[-1][2]["red"], res[-1][2]["blue"]   # 1.5 s into the clear
    assert rd["phase"] == "stall_spin" and rc.wz <= -1.9 and abs(rc.vx) < 0.02 and abs(rc.vy) < 0.02
    # clockwise: the body at the ball (west of red) moves +y, out of the mouth on the ball's side, never goalward
    assert bd["phase"] == "stall_yield" and bc.vx < -0.1 and bc.wz == 0.0   # straight back, away from the ball
    # the guards cap translation only: a pure turn by a net / post and next to the other robot passes untouched
    br, spin = Brain(RED, FLOOR), Cmd(0.0, 0.0, -2.0)
    assert br._fence_guard(Pose(1.45, 0.5, 0.0), spin, ON)[0].wz == -2.0
    assert br._opp_guard(Pose(1.45, 0.5, 0.0), spin, [Pose(1.05, 0.5, 0.0)], ON).wz == -2.0


def test_no_clear_when_off_moving_far_from_goal_or_the_keeper_is_field_side():
    def clears(res):
        return any(r[1].get("red", {}).get("coach_task") == "clear" for r in res)
    assert not clears(play({**ON, "stall_s": 0.0}, 90))                        # off
    assert not clears(play(ON, 90, ball=lambda t: (1.25, 0.05 + 0.08 * t)))   # the ball rolls on (0.08 m/s)
    far = (0.55, 0.15)
    assert not clears(play(ON, 90, ball=lambda t: far, red=(0.82, 0.15, math.pi), blue=(0.25, 0.15, 0.0)))
    # Dec 2 floor (run 20261203T000908Z t 34-46 s): the ball dead on the goal line by the post, its keeper field-side:
    # a spin would push it into the mouth, so no clear
    post = (FLOOR.length / 2 - 0.005, 0.58)
    assert not clears(play(ON, 90, ball=lambda t: post, red=(1.40, 0.65, math.pi), blue=(1.35, 0.32, 0.0)))


def test_clear_ends_when_the_ball_moves_then_cools_down():
    res = play(ON, 150, ball=lambda t: BALL if t < 2.4 else (BALL[0], BALL[1] + 0.3))
    tasks = [r[1]["red"]["coach_task"] for r in res]
    i = tasks.index("clear")
    assert "clear" not in tasks[int(2.45 * 30):]   # the ball moved 0.3 m: normal tasks, and no new watch (cool-down)
    assert res[i][0] < 2.4

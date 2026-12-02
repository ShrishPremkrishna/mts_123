"""gait_mode: the gait as a brain decision (auto = today, trot, gallop) and the per-gait tuning (brain._gait_p,
_gallop, _fast_gate with the gal_* thresholds). Run from final_project/: pytest fc/tests -q"""
import math

from fc.brain import DEFAULTS, TUNE, Brain, merged
from fc.core import Ball, Cmd, Field, Pose, RobotCfg, RobotObs, World

WF = Field(length=3.36, width=2.70, goal_width=1.22, goal_depth=0.30, ball_radius=0.089, robot_radius=0.18)
BLUE = RobotCfg("blue", "blue", 10, "", "stock")
# play-like shaping (config/presets/play.json): max_vx 0.8, the gait commitment and the entry gate on
PLAY = merged({"fast_yaw_bias_deg": 0.0, "max_vx": 0.8, "max_vy": 0.3, "max_wz": 2.0, "accel_vx": 0.6,
               "decel_vx": 1.0, "accel_wz": 4.0, "decel_wz": 2.0, "max_alat": 0.6, "gait_up_s": 0.3,
               "gait_min_fast_s": 1.5, "fast_gate_deg": 15.0, "spin_deg": 110.0, "vy_vx_max": 0.5})
GAL = {**PLAY, "gait_mode": "gallop"}
TROT = {**PLAY, "gait_mode": "trot"}
LO, HI = TUNE["gait_lo"], TUNE["gait_hi"]


def world(t, me, ball=None, other=None):
    robots = {"blue": RobotObs("blue", Pose(*me), t)}
    if other is not None:
        robots["red"] = RobotObs("red", Pose(*other), t)
    return World(t, None if ball is None else Ball(ball[0], ball[1], 0.0, 0.0, t), robots)


def run(q, me, n=60, ball=None, other=None):
    b = Brain(BLUE, WF)
    return b, [b.decide(world(i / 30, me, ball, other), q) for i in range(n)]


def goto(x, y=0.0):
    return {"role_mode": "goto", "goto_x": x, "goto_y": y}


def test_gait_mode_is_a_choice_and_auto_is_the_default():
    from fc.app import CHOICES
    assert DEFAULTS["gait_mode"] == "auto" and CHOICES["gait_mode"] == ["auto", "trot", "gallop"]
    assert not ({"gait_tune"} | {k for k in TUNE if k.startswith("gal_")}) & set(DEFAULTS)


def test_auto_ignores_every_gallop_constant():
    """Mode auto is today's brain: the gallop thresholds and the fast-gait tuning never touch it (the scenarios below
    give the same commands with those constants at absurd values; the full sim matches bit-for-bit, see the commit)."""
    wild = {"gal_deg": 90.0, "gal_out_deg": 90.0, "gal_wz": 9.0, "gal_run_m": 0.0, "gal_run_out_m": 0.0,
            "gal_ball_m": 0.0, "gal_ball_out_m": 0.0, "gal_fence_m": 0.0, "gal_fence_out_m": 0.0, "gal_opp_m": 0.0,
            "gal_opp_out_m": 0.0, "gal_up_vx": 0.0, "gal_vx": 1.5,
            "gait_tune": {"fast": {"max_alat": 0.01, "accel_vx": 0.05, "decel_vx": 0.05, "dribble_look_s": 3.0,
                                   "dribble_close": 0.0}}}
    scen = [({**PLAY, **goto(1.2)}, (-1.4, 0.0, 0.0), None, None),           # an open walk (fast in auto)
            ({**PLAY, **goto(1.2)}, (-1.4, 0.0, 0.3), None, None),           # gated (heading)
            ({**PLAY, "role_mode": "attack"}, (-1.2, 0.3, 0.0), (0.4, 0.1), None),
            ({**PLAY, "role_mode": "attack", "coach_task": "attack"}, (-1.2, -0.4, 0.5), (0.2, 0.0), (0.9, 0.2, 3.1))]
    for q, me, ball, other in scen:
        _, base = run(q, me, 90, ball, other)
        _, same = run({**q, "gait_mode": "auto", **wild}, me, 90, ball, other)
        assert [c for c, _ in base] == [c for c, _ in same]
    assert any(c.vx >= HI for c, _ in run({**PLAY, **goto(1.2)}, (-1.4, 0.0, 0.0), 90)[1])


def test_trot_never_commands_the_fast_gait():
    """trot = max_vx capped at gait_lo: an open 2.6 m walk at max_vx 0.8 and an attack stay <= gait_lo."""
    for q, me, ball in (({**TROT, **goto(1.2)}, (-1.4, 0.0, 0.0), None),
                        ({**TROT, "role_mode": "attack"}, (-1.3, 0.0, 0.0), (0.5, 0.0))):
        _, res = run(q, me, 120, ball)
        vxs = [c.vx for c, _ in res]
        assert max(vxs) <= LO + 1e-9 and max(vxs) > 0.4


def test_gallop_runs_fast_on_an_open_straight_run():
    """A goto walk facing an open 2.6 m run up-shifts to the one fast speed gal_vx (max_vx 0.8 is not used: more
    command walks no faster); a moderate want (0.4, a running phase, room) is lifted to gal_vx where auto would
    trot at it; a want a guard / arrival cut (self.slow) or a stale pose is never lifted."""
    b, res = run({**GAL, **goto(1.2)}, (-1.4, 0.0, 0.0), 45)
    vxs = [c.vx for c, _ in res]
    assert abs(max(vxs) - TUNE["gal_vx"]) < 1e-9 and b.fast
    assert not [v for v in vxs if LO + 1e-9 < v < HI - 1e-9]   # stepped across the band, never inside
    g = Brain(BLUE, WF)
    g.gate_why = None
    assert g._gallop(Cmd(0.4, 0, 0), {"phase": "dr_chase"}, GAL).vx == TUNE["gal_vx"]
    assert g._gallop(Cmd(0.8, 0, 0), {"phase": "dr_chase"}, GAL).vx == TUNE["gal_vx"]
    assert g._gallop(Cmd(0.4, 0, 0), {"phase": "dr_chase"}, {**GAL, "max_vx": 0.6}).vx == 0.6
    assert g._gallop(Cmd(0.3, 0, 0), {"phase": "dr_chase"}, GAL).vx == 0.3             # under gal_up_vx: as wanted
    g.slow = True                                                                       # a guard cut the want
    assert g._gallop(Cmd(0.5, 0, 0), {"phase": "dr_chase"}, GAL).vx == LO and g.gate_why == "slow"
    g.slow, g.gate_why, g.pose_age = False, None, 0.5                                   # pose 0.5 s old
    assert g._gallop(Cmd(0.5, 0, 0), {"phase": "dr_chase"}, GAL).vx == LO and g.gate_why == "pose"
    g.pose_age, g.gate_why = 0.0, None
    assert g._gallop(Cmd(0.4, 0, 0), {"phase": "guard"}, GAL).vx == 0.4                 # not a running phase ...
    assert g._gallop(Cmd(0.7, 0, 0), {"phase": "guard"}, GAL).vx == LO                  # ... trots
    assert g._gallop(Cmd(-0.2, 0, 0), {"phase": "goto"}, GAL).vx == -0.2                # backing up: untouched
    assert g._gallop(Cmd(0.4, 0, 0), {"phase": "goto"}, PLAY).vx == 0.4                 # auto: untouched


def test_gallop_trots_for_a_turn_the_touch_zone_a_fence_and_a_robot():
    b = Brain(BLUE, WF)

    def why(pose, tgt, others=(), carry=None, ball=None, intercept=None, fast=False):
        b.fast = fast
        dbg = {"target": list(tgt)}
        if intercept:
            dbg["intercept"] = list(intercept)
        b._fast_gate(Pose(*pose), dbg, carry, [Pose(*o) for o in others], GAL, ball)
        return b.gate_why

    assert why((-1.4, 0.0, 0.0), (1.2, 0.0)) is None                                  # open straight run
    assert why((-1.4, 0.0, 0.0), (1.2, 1.2)) == "heading"                             # 25 deg off the nose
    assert why((0.0, 0.8, math.pi / 2), (0.0, 3.0)) == "fence"                        # 0.37 m of floor ahead
    assert why((-1.4, 0.0, 0.0), (1.2, 0.0), others=[(-0.7, 0.2, 0.0)]) == "robot"    # 0.73 m away
    # the touch zone: the ball near, even carried straight at the goal (the carry trots in gallop) ...
    assert why((-1.0, 0.0, 0.0), (-0.5, 0.0), carry=(-0.73, 0.0), intercept=(-0.73, 0.0)) == "ball"
    # ... and an approach's fast run must be long beyond it: 1.2 m to the ball is 0.6 m of fast run (< gal_run_m)
    assert why((-1.4, 0.0, 0.0), (-0.2, 0.0), carry=(-0.2, 0.0), intercept=(-0.2, 0.0)) == "short"
    assert why((-1.4, 0.0, 0.0), (0.2, 0.0), carry=(0.2, 0.0), intercept=(0.2, 0.0)) is None
    # walking back: a ball behind us is no touch (gallop), one ahead is
    assert why((0.5, 0.0, math.pi), (-1.4, 0.0), ball=(0.8, 0.0)) is None
    assert why((0.5, 0.0, math.pi), (-1.4, 0.0), ball=(0.1, 0.0)) == "ball"
    # a decided trot while fast is a real slow-down: the commitment lets it down-shift at once
    b.fast, b.fast_t, b.slow, b.gate_why = True, 0.0, False, "fence"
    want = b._gallop(Cmd(0.8, 0, 0), {"phase": "goto", "target": [0, 0]}, GAL)
    assert want.vx == LO and b.slow
    assert b._gait(want, 0.2, GAL).vx == LO and not b.fast and b.gait_note == "forced"
    # in a walk: 30 deg off the target it never leaves the trot (dbg gate heading); auto at 17 deg would up-shift
    _, res = run({**GAL, **goto(1.2)}, (-1.4, 0.0, 0.5), 45)
    assert max(c.vx for c, _ in res) <= LO + 1e-9 and res[-1][1].get("gate") == "heading"


def test_gallop_hysteresis_no_flapping_at_the_heading_edge():
    """Entry within gal_deg (20), exit only past gal_out_deg (35): a heading wobbling 15-30 deg off the aim keeps a
    fast stint fast, and one wobbling 25-40 deg keeps a trot in trot; no gait change per wobble."""
    q = {**GAL, "gait_up_s": 0.0}

    def gaits(degs):
        b, out = Brain(BLUE, WF), []
        for i, deg in enumerate(degs):
            b.slow = False                       # (decide clears it every tick)
            dbg = {"phase": "goto", "target": [1.4, 0.0]}
            b._fast_gate(Pose(-1.4, 0.0, -math.radians(deg)), dbg, None, [], q)
            out.append(b._gait(b._gallop(Cmd(0.8, 0, 0), dbg, q), i / 30, q).vx >= HI)
        return out

    g = gaits([10.0] * 30 + [15.0, 30.0] * 45)   # straight, then wobbling across gal_deg
    assert all(g)
    g = gaits([25.0, 40.0] * 60)                 # never inside gal_deg: trots throughout
    assert not any(g)
    g = gaits([10.0] * 30 + [30.0, 40.0] * 45)   # past gal_out_deg: one down-shift, and it stays down
    assert all(g[:31]) and not any(g[32:])


def test_fast_gait_tuning_switches_with_the_gait():
    """gait_tune "fast" applies in gallop while fast or committing (never looser than the setting, a lookahead
    never shorter); trot, auto and a trotting gallop use the settings as they are."""
    b = Brain(BLUE, WF)
    assert b._gait_p(GAL) is GAL                                               # trotting: unchanged
    b.want_fast_t = 0.0                                                        # committing to the fast gait
    q = b._gait_p(GAL)
    assert (q["max_alat"], q["accel_vx"], q["decel_vx"], q["dribble_look_s"], q["dribble_close"]) == \
        (0.4, 0.5, 0.6, 0.8, 0.45)
    b.want_fast_t, b.out = None, Cmd(0.58, 0.0, 0.0)                         # ramping down out of it
    assert b._gait_p(GAL)["max_alat"] == 0.4
    b.out, b.fast = Cmd(), True
    assert b._gait_p(GAL)["max_alat"] == 0.4 and b._gait_p(PLAY) is PLAY       # auto never schedules
    assert b._gait_p({**GAL, "max_alat": 0.3, "dribble_look_s": 1.0})["max_alat"] == 0.3   # never looser
    assert b._gait_p({**GAL, "max_alat": 0.3, "dribble_look_s": 1.0})["dribble_look_s"] == 1.0
    assert b._gait_p({**GAL, "max_alat": 0.0, "decel_vx": 0.0})["max_alat"] == 0.4      # off -> the fast value
    assert b._gait_p({**GAL, "decel_vx": 0.0, "accel_vx": 0.3})["decel_vx"] == 0.3      # 0 = same as accel
    assert b._gait_p(TROT)["max_vx"] == LO and b._gait_p({**TROT, "max_vx": 0.3})["max_vx"] == 0.3
    # shaping a fast turn: the fast turn cap (|vx wz| <= 0.4) in gallop, play's 0.6 in auto
    peaks = {}
    for name, q in (("gallop", GAL), ("auto", PLAY)):
        b = Brain(BLUE, WF)
        b.fast, b.fast_t, b.out = True, 0.0, Cmd(0.7, 0.0, 0.0)
        res = [b._smooth(Cmd(0.8, 0.0, 1.0), 1 / 30, b._gait_p(q), i / 30) for i in range(30)]
        peaks[name] = max(abs(c.vx * c.wz) for c in res)
    assert peaks["gallop"] <= 0.4 + 1e-6 < peaks["auto"] <= 0.6 + 1e-6


def test_gallop_preset_is_play_plus_gallop():
    """Presets never stack: gallop.json copies play.json's keys and adds gait_mode gallop; keep the two in step."""
    import json

    from fc.core import CONFIG
    play = json.loads((CONFIG / "presets" / "play.json").read_text())
    gal = json.loads((CONFIG / "presets" / "gallop.json").read_text())
    strip = lambda d: {k: v for k, v in d.items() if k != "_note"}  # noqa: E731
    assert strip(gal) == {**strip(play), "gait_mode": "gallop"} and "gait_mode" not in play

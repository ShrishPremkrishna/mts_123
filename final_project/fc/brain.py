"""Pupper FC v1 brain: one robot's decision on a World snapshot -> body-frame Cmd. Pure logic (stdlib only); the
same object drives the sim and the real robots.

The system, from the top:
  World (camera: robots + ball, with capture times) -> Brain.decide -> Cmd (vx, vy, wz), once per loop tick (30 Hz).
  1. Where am I? The camera sees the past (~0.1-0.2 s): roll our pose forward by the commands sent since (_predict).
     Own tag hidden: keep playing on that dead-reckoned pose for a while, slower (vs a human only, see 4); every
     mode stops once that blind walk reaches blind_max_m (1 m) since the last fix.
  2. Where is the ball? The last sighting led by its velocity; a constant-deceleration rolling model predicts it.
  3. Who does what (role)? With two robots tracked the Coach (bottom of this file) assigns a task to each robot
     (attack = play the ball; defend = shadow goal-side, on the guard line the keeper). Alone (vs a human) the robot
     defends while the ball threatens its goal and attacks otherwise (_solo_role, _hard_role under pressure).
  4. Vs a human only (no Coach task): the ball model also spots foreign touches and then smooths and commits to the
     ball ("contested"), the role rules commit harder under pressure, the keeper slides along a wide mouth, and the
     robot keeps going through short tag dropouts (own tag or ball hidden under the human).
  5. Attack = dribble (_attack_dribble): meet the ball where it will be (fixed point of "ball after our ETA"), steer by
     pure pursuit bounded by lateral acceleration, line up behind it with the ball beside the nose (dribble_side_m),
     hit it firmly (closing 0.55 m/s) and keep driving through.
     Defend = keeper (_defend): hold the middle of the mouth, shift toward a threatening ball; walk back, block
     or clear a slow ball in front of goal, or sweep one off the goal line (gk_sweep_v).
  6. Safety on every command: fences (targets kept wall_margin_m off the fence segments; goal mouths are open, posts
     and nets kept robot_radius + goal_clear_m away; speed toward any of them capped to what can brake; a ball on a
     fence is pushed along it (wall_along_deg, never steeply into it; a corner ball is left to the referee); 1v1 at a goal with our tag or the ball unseen: hold), any other tracked robot (no rams,
     bodies >= opp_gap_m apart, any role), contact speed near the ball, the gait band, rate limits (shape).

Geometry: B = ball, u = unit push direction (ball -> aim point in the attack goal), n = u rotated +90 deg. For the robot
R, a = (R-B).u (negative = behind the ball), l = (R-B).n (offset from the shot line), phi = atan2(l, a) (+-pi = behind).

Settings that matter (DEFAULTS; params.json / a preset / `ctl set` change them; every other number is a fixed tuning
constant in TUNE, measured or found in the sim; notes/brain.md has the experiments):
  role_mode         auto (Coach / solo rules) | attack | defend | goto (per-call goto_x, goto_y, goto_yaw)
  goto_tol_m        goto: close enough to the target, m
  max_vx, max_vy, max_wz   speed caps, m/s and rad/s (the walker itself is capped by the preset's _stack speed_cap)
  accel_vx, accel_wz       acceleration limits, m/s^2 and rad/s^2
  decel_vx, decel_wz       braking limits toward zero (0 = same as accel)
  ball_decel        ball rolling deceleration, m/s^2 (measure with `ctl rollcal`)
  act_lag_s         command -> motion delay, s (pose prediction, fence braking)
  fast_yaw_bias_deg the fast gait walks this far off its tag heading, deg (step test; floor: -8 = to the right)
  wall_margin_m     robot centre keeps this far from every fence segment, m (owner Dec 1: 0.20). Goal mouths and goal
                    interiors are open; posts and nets keep the body goal_clear_m (0.08) away
  wall_brake        deceleration the fence guard allows for, m/s^2 (lower = brakes earlier)
  aggression        Coach, 0..1: how close the ball player may come to the other robot (stop at 0.45 - 0.09a m,
                    never under 2 robot_radius + opp_gap_m = 0.42 m)
  goto_db_deg       heading deadband, deg (0 = off): heading error below it -> wz exactly 0 (the robot's IMU heading
                    hold steers); turning again only above twice it, never with |wz| < wz_floor 0.15 (_head_db)
  yaw_tau_s         steering heading low-pass, s (0 = off): the yaw the steering laws use is smoothed (rolled on by the
                    executing turn, so no lag on a commanded turn); positions use the raw yaw (_steer_yaw)
  gait_up_s, gait_min_fast_s   gait commitment, s (0 = off): the walker hard-switches trot -> fast gait at vx 0.5
                    (no blend, trained on 3-8 s steps of one gait), so the brain up-shifts only after wanting the fast
                    gait gait_up_s and then stays fast >= gait_min_fast_s unless it really must slow (_gait)
  spin_deg          dribble speed law, deg (0 = off: v_des 0 beyond 75 deg off the nose): one continuous law for
                    route / chase / carry, v_des <= max_vx cos^2(alpha) but >= arc_vx (an arc, not a stop) while the
                    carrot is within spin_deg of the nose; turn on the spot above it until back under spin_out_deg
  carrot_blend_deg  dribble route -> chase hand-over, deg (0 = off: the carrot jumps at the switch): from the chase
                    boundary (|phi| = behind_cone_deg) out to this much further behind the ball the chase carrot is
                    blended from the route's, so the aim point is one continuous function of phi
  vy_vx_max         no sideways at speed, m/s (0 = off): shape cuts vy to 0 at |vx| >= vy_vx_max (the fast gait),
                    full vy below 0.8 of it, linear between (Dec 2: the 26 deg tilt came at vx 0.79, vy -0.28)
  fast_gate_deg     fast-gait entry gate, deg (0 = off): up-shift only into a clean straight run: heading error to
                    the aim < this, |wz| <= gate_wz, the run >= gate_run_m, the ball >= gate_ball_m away (unless
                    carrying it straight at the goal), no fence within gate_fence_m ahead, no robot within gate_opp_m;
                    else trot. Once fast, gait_min_fast_s holds as before (_fast_gate, _gait; dbg gait "gated")
  gk_sweep_v        keeper sweep, m/s (0 = off): a ball slower than this just in front of our goal mouth (where the
                    clear has no room), which the keeper is behind for the push and reaches first or with its stage
                    clear of the other robot, is pushed along the goal line to its side and gk_sweep_deg out of the
                    goal; no other robot may stand ahead on the ball's path, and the keeper never walks into the ball
                    from the field side (no goalward touch); then guard (_sweep, _sweep_guard; dbg phase sweep_*)
  opp_gap_m         bodies (robot_radius circles) never closer than this, m, any role (owner, Dec 1: 0.06)
  opp_push_v, opp_ball_gap_m   lean on a shared ball, m/s (0 = off) and m: with the ball between us and the other
                    robot the body floor is opp_ball_gap_m (-0.08: 0.28 m centres, the ball keeps them apart) and the
                    closing speed is capped at opp_push_v, so both push the ball and it squeezes out (_opp_guard)
  aim_open_m        shoot past the keeper, m (0 = off: aim at the goal centre, or the Coach's coach_aim_y): with a
                    keeper in the attacked mouth (the other robot nearest that goal line, within aim_gk_m of it) every
                    aim (the dribble, the push frame, the fast-gait gate, the fence-ball aim) goes to the goal line
                    aim_open_m inside the post on the side away from it; the side is kept until the keeper is
                    aim_switch_m over onto it (_open_side, _aim)
  aim_cone_deg      close to the attacked mouth, deg (0 = off): no aim more than this off straight-in, measured from the
                    mouth's nearest point: a ball by a post just in front of the line is pushed in, not along the
                    goal line to the far side (_aim)
  end_along         the attacked end fence beside the mouth (0 = off: aim straight at the goal, 1 = on): the ball is
                    pushed along that fence toward the mouth: parallel to it, or 10-20 deg into it when the ball is
                    too close to the fence to stand beside (_wall_aim, _feasible_dir). No angle off the fence: a
                    push away from the attacked goal line is never allowed (_feasible_dir)
  gk_lag_s          keeper reaction delay, s (0 = off): the guard-line target (_gk_target) follows the ball as it was
                    gk_lag_s ago, so a quick change of direction beats it; the clear / sweep / block decisions, the
                    sweep's goal guard and the safety guards stay on the current ball (_gk_ball)
  gk_commit         how early the keeper commits, a scale on the ball distances (gk_far_m, gk_near_m; from our goal
                    centre) between which it slides from the middle of the mouth onto the ball's line (_gk_target).
                    1 = as before (2.2 m -> 1.0 m); 0.7 = 1.54 m -> 0.7 m: it holds the middle longer and has further
                    to go when the shot comes. A ball rolling at goal still pulls it over by time (gk_tgoal_s)
  gait_mode         the gait as a decision, per match (auto = today: the gait follows the vx a phase happens to want):
                    trot = never the fast gait (max_vx capped at gait_lo: the clean max_vx 0.45); gallop = the fast
                    gait wherever there is room: a running phase (dribble route / chase, goto, return) that wants
                    >= gal_up_vx is lifted to gal_vx, and it trots for the touch zone and the carry, turns, fences,
                    robots, short runs and backing up (the entry gate with looser gal_* thresholds, left past wider
                    *_out ones; the gait commitment still holds). While in or committing to the fast gait the
                    gait_tune "fast" values apply (gentler lateral accel and braking, longer lookahead, softer touch)
                    (_gallop, _gait_p). Floor: untested (sim only, Dec 2)
  shot_vx           the shot, m/s (0 = off; at most gait_lo, trot): in dribble line mode, the ball within
                    shot_range_m of the attacked goal line, lined up (shot_deg, shot_lat), at the ball, the push ray
                    inside the mouth and the ball's path to the goal line clear of every other robot's body: walk
                    through the ball at shot_vx; then release (stop pushing, shot_hold_s at most) once the ball runs
                    ahead or another robot is within the guard floor + shot_rel_m, instead of following it into the
                    keeper. The guards stay on the body unchanged (_shot; dbg shot strike / release)
"""
from __future__ import annotations

import math

from .core import Cmd, Field, Pose, RobotCfg, World, wrap

# Entry points: Brain(cfg, field).decide(world, params) -> (Cmd, dbg), once per tick per robot; Brain.sent(cmd) when
# the app sent something else; Coach(brains, field).update(world, params) -> per-robot params (1v1 tasks);
# shape(cmd, prev, dt, params), the output limiter the app also puts its own commands through; TiltThrottle, the
# app's late catch on a tilting robot; merged(params), the full parameter set. No files, sockets or threads here.
# Units and frames: field frame in metres (origin at the field centre, +x toward the east goal, +y north; blue
# defends -x), yaw in rad wrapped by core.wrap; a Cmd is in the body frame (vx forward, vy left, m/s; wz rad/s,
# counter-clockwise positive). Settings named *_deg are degrees and converted where used; times are World.t
# seconds (the app's clock; every observation carries its own capture time).
# Names used throughout: B ball (x, y), bv its velocity, P the meeting point, u the unit push direction, n = u
# turned +90 deg, S a stage point (where the robot stands behind the ball before pushing), G a goal / guard point,
# s = +1 when our own goal is at +x else -1, c = ball_radius + robot_radius (centre distance at touch).
# dbg (logged every tick): role (attack | defend | goto | idle), phase (what the robot is doing now; play.ACTION has
# a label for each), target ([x, y] or None), plus extras per phase.

DEFAULTS = {
    "role_mode": "auto",
    "max_vx": 0.30, "max_vy": 0.15, "max_wz": 1.0,
    "accel_vx": 0.6, "accel_wz": 2.0, "decel_vx": 0.0, "decel_wz": 0.0,
    "ball_decel": 0.149, "act_lag_s": 0.15, "fast_yaw_bias_deg": -8.0,
    "wall_margin_m": 0.20, "wall_brake": 0.8, "aggression": 0.75, "goto_tol_m": 0.08,
    # floor-tuned live (Dec 1 night regression: max_alat 0.4 made a 1.6 m turn circle at 0.8 m/s; dribble_side_m 0.09
    # shimmied the robot sideways at the ball): the centripetal cap |vx wz| (m/s^2, 0 = off) and the dribble line's
    # offset beside the ball line (TUNE comments explain both)
    "max_alat": 0.4, "dribble_side_m": 0.09,
    # gait commitment (_gait), s, 0 = off: up-shift to the fast gait only after wanting it this long; once fast stay
    # fast at least this long unless a real slow-down is needed (stop, turn on the spot, guard, ball close, arrival)
    "gait_up_s": 0.0, "gait_min_fast_s": 0.0,
    # heading deadband (Brain._head_db), deg, 0 = off: below it wz is exactly 0 (the robot's IMU heading hold
    # steers), the turn comes back above twice it, and a nonzero wz is >= wz_floor
    "goto_db_deg": 0.0,
    # steering heading low-pass time constant (Brain._steer_yaw), s, 0 = off
    "yaw_tau_s": 0.0,
    # dribble speed law (_attack_dribble), deg, 0 = off (the old cliff: v_des 0 beyond 75 deg off the nose): turn on
    # the spot only beyond spin_deg; below it v_des <= max_vx cos^2(alpha), never under arc_vx
    "spin_deg": 0.0,
    # no sideways at speed (shape), m/s, 0 = off: vy 0 at |vx| >= vy_vx_max, tapering in from 0.8 of it
    "vy_vx_max": 0.0,
    # dribble route -> chase carrot hand-over (_attack_dribble), deg of phi past behind_cone_deg, 0 = off
    "carrot_blend_deg": 0.0,
    # fast-gait entry gate (_fast_gate), deg, 0 = off: up-shift only when the fast stint will be a clean straight run
    "fast_gate_deg": 0.0,
    # keeper sweep (_sweep), m/s, 0 = off: a ball slower than this at our goal mouth, which the keeper reaches first or
    # without the other robot in the way, is pushed out along the goal line to the near side, never goalward
    "gk_sweep_v": 0.0,
    # other robots (_opp_guard): bodies (robot_radius circles) never closer than opp_gap_m, any role (owner, Dec 1).
    # opp_push_v (m/s, 0 = off): with the ball between the two, the floor is opp_ball_gap_m instead (the ball keeps
    # the bodies apart) and the closing speed is capped at opp_push_v: both lean on the ball
    "opp_gap_m": 0.06, "opp_push_v": 0.0, "opp_ball_gap_m": -0.08,
    # shoot past the keeper (_open_side, _aim), m, 0 = off: aim this far inside the post on the side away from the
    # keeper of the attacked goal
    "aim_open_m": 0.0,
    # close to the attacked mouth, deg, 0 = off: the aim is never more than this off straight-in (measured from the
    # nearest point of the mouth). A ball by a post just in front of the line was aimed at the far side of the mouth:
    # a push along the goal line into the keeper, from a stage point outside the post against the end fence
    "aim_cone_deg": 0.0,
    # the attacked end fence beside the mouth, 0 = off (aim straight at the goal: a ball a little off that fence
    # beside the post was pressed 41-74 deg into it, Dec 3 audit), 1 = on: pushed along the fence toward the mouth
    # (parallel; _feasible_dir turns it 10-20 deg into the fence for a ball too close to stand beside); once it is in
    # front of the mouth the normal aim takes over
    "end_along": 0.0,
    # keeper reaction delay (_gk_ball), s, 0 = off: the guard-line target follows the ball as it was this long ago
    "gk_lag_s": 0.0,
    # how early the keeper commits (_gk_target): scales gk_far_m / gk_near_m; 1 = as before, smaller = later
    "gk_commit": 1.0,
    # the gait as a decision (_gallop): "auto" = today (the gait follows the wanted vx), "trot" = never the fast gait
    # (max_vx capped at gait_lo), "gallop" = the fast gait wherever there is room (app CHOICES)
    "gait_mode": "auto",
    # the shot (_shot), m/s, 0 = off: lined up near the attacked goal with a clear path past its keeper, walk through
    # the ball at this speed (absolute), then release it instead of following it into the keeper
    "shot_vx": 0.0,
}

TUNE = {
    # timing and staleness (s)
    "pose_stale_s": 1.0, "ball_stale_s": 1.0, "ball_lead_max_s": 0.4,
    "blind_max_m": 1.0,     # own tag hidden: stop once the dead-reckoned walk since the last fix is this long (m)
    "accel_vy": 0.5, "fast_yaw_vx": 0.5,            # fast_yaw_bias_deg applies above this commanded vx
    # sideways speed given up while turning (shape): no vy at |wz| >= vy_wz_full rad/s. Nov 30 floor: the keeper
    # rolled over 1 s after guard took over 40-75 deg off its heading (vy 0.3 + wz 0.65 + a vx reversal)
    "vy_wz_full": 1.0,
    # the robot's heading hold (robot/imu/heading_hold.py yaw_threshold) replaces a walking |wz| < 0.1 with its own
    # correction: shape sends 0 (below wz_min / 2) or +-wz_min, so what we send (and _predict rolls) is what happens
    "wz_min": 0.1,
    "wz_floor": 0.15,     # with the heading deadband on (goto_db_deg): the smallest nonzero wz we send
    # Nov 30 floor: every fall / near-fall came in a fast yaw swing, often with a speed change (tilt > 20 deg 0.1 % ->
    # 2.5 % of moving samples vs Nov 27). shape caps the centripetal |vx wz| at max_alat m/s^2: vx slows (at decel_vx)
    # toward max_alat / |wz| for the turn wanted or still running, and wz waits for it. A pose older than pose_turn_s
    # (tag hidden, camera gap) lets wz decay to 0 and never speeds up or reverses (_smooth); brain stops ramp too
    "pose_turn_s": 0.3,   # max_alat is a setting (DEFAULTS)
    # the walker clips backward vx at its max_vx_backward 0.3 (Nov 27 keeper: -0.75 commanded walked ~0.21 m/s); a
    # bigger ramp state only delayed reversals. On a robot the app overrides max_vx_back with the stack's reported
    # back cap (fcctl status back_cap: --back-cap, else 0.3; app._with_back_cap). Keeper on its line (guard): vx accel (and braking) limit
    # (2.5 -> 2.2 Nov 30: gentler shuffle reversals; -> 1.2 Nov 30 evening, the falls: ~5 pt of gallery saves; notes/brain.md)
    "max_vx_back": 0.3, "gk_accel_vx": 1.2,
    # steering gains (rad/s per rad, m/s per m) and the walker's gait switch: forward commands avoid (gait_lo, gait_hi)
    "k_turn": 1.0, "k_vy": 1.5, "gait_lo": 0.45, "gait_hi": 0.60, "gait_hold_s": 0.5,
    # fast-gait entry gate (fast_gate_deg on; Dec 2 step trials: straight fast 11-13 deg tilt, trot 6-7; the tips
    # came from gait changes, braking and turning in the fast gait): max |wz| rad/s, min run to the aim m, min ball
    # distance m (centres), min free floor ahead of the body to the fence m, min distance to another robot m (centres)
    "gate_wz": 0.4, "gate_run_m": 1.0, "gate_ball_m": 0.6, "gate_fence_m": 0.4, "gate_opp_m": 0.6,
    # near the ball: closing speed capped from max_vx at contact_slow_m (surface gap) down to contact_vx at touch
    "contact_vx": 0.3, "contact_slow_m": 0.5,
    # push controller (a defender clearing a ball): stage k_curve*|l| behind the ball, walk push_ahead through it
    "k_curve": 1.2, "behind_cone_deg": 120, "clear_margin": 0.12, "orbit_hold_s": 2.0, "orbit_slack": 0.10,
    "push_ahead": 0.4, "push_turn_scale": 0.5, "push_lat_tol": 0.12, "aim_y_frac": 0.0, "push_max_heading_deg": 40,
    # keeper: guard line goalie_dist in front of the goal line; clear a slow ball inside the clear zone
    "goalie_dist": 0.25, "goalie_margin": 0.05, "goalie_reach": 0.35,
    # the defender's position hold (shadow point or guard point), on our position act_lag_s ahead (what the walker
    # will have done with the last command). Dec 1 floor logs: camera age 0.15-0.16 s (rolled forward by _predict),
    # command -> motion 0.14-0.16 s, tag noise ~2 mm median / 7 mm p90 per frame, plus gait sway. Gain k_hold so
    # k x delay stays <= 0.6 even if the prediction were worthless (0.3 s), hold_db_m deadband (gait sway), and a
    # speed below hold_vmin (the walker barely moves under ~0.1 m/s) is never asked for: at rest until the error
    # asks for hold_vmin, then at least hold_vmin until inside the deadband (_hold). A shot coming at the
    # mouth: k_goalie, no deadband (the old gain 6 everywhere oscillated: floor replay, jockey / guard reversals)
    "k_hold": 2.0, "hold_db_m": 0.05, "hold_vmin": 0.06, "k_goalie": 6.0,
    "goalie_vmax": 0.45,   # guard stays in the slow gait (0.75 -> 0.45 Nov 30: no gait-band steps in goal, -1 pt saves)
    "return_vx": 0.75, "return_back_vx": 0.25,
    "clear_depth": 0.55, "clear_width_extra": 0.25, "clear_max_speed": 0.25, "clear_lat_v": 0.3, "clear_line_m": 0.15,
    "gk_far_m": 2.2, "gk_near_m": 1.0, "gk_edge_m": 0.15, "gk_tgoal_s": 2.5,
    "gk_asym_m": 0.15,     # pre-shot keeper offset toward its slow (backward) side, m (_gk_target)
    "gk_line_min": 0.6,    # no shot coming: guard y >= this share of the ball's y (ball-goal line nearer in)
    # square up at the ball (push_max_heading_deg off the line): step back this fast while the body is that close
    "square_back_vx": 0.15,
    "avoid_radius": 0.55, "avoid_gain": 1.0, "field_margin": 0.12, "goto_yaw_tol_deg": 8,
    # solo roles (no Coach): defend a ball reaching our goal line within the horizon (or moving in our third)
    "solo_hold_s": 1.0, "solo_def_vmin": 0.15, "solo_def_horizon_s": 3.0, "solo_def_margin": 0.3, "solo_third": 0.333,
    "solo_reach_s": 0.4,
    # dribble: lateral acceleration (m/s^2), jerk (m/s^3), pursuit lookahead (m + s*speed), closing speed at touch
    "dribble_alat": 1.0, "dribble_jerk": 4.0, "dribble_look_m": 0.5, "dribble_look_s": 0.5, "dribble_close": 0.55,
    "dribble_margin": 0.65, "dribble_horizon_s": 3.0, "dribble_gait_gain": 0.88, "dribble_onset_s": 0.4,
    "dribble_cone_deg": 30, "dribble_near_m": 0.15, "dribble_line_m": 0.9, "dribble_line_lat": 0.3,
    "dribble_line_deg": 70, "dribble_line_look": 0.8, "dribble_db_deg": 7, "dribble_k_vy": 3.0, "dribble_k_head": 2.0,
    "dribble_commit_s": 0.3, "dribble_commit_wz": 0.8,
    # the dribble speed law with spin_deg on: arc at >= arc_vx (m/s) while the carrot is within spin_deg of the nose;
    # a turn on the spot ends below spin_out_deg (Dec 2 run 20261202T072926Z: the 75 deg cliff stopped the robot
    # 27 times a minute, 21 of 40 for < 0.3 s, 27 from vx > 0.3, each one dropping the fast gait)
    "arc_vx": 0.25, "spin_out_deg": 70.0,
    # the robot walks a line this far beside the ball line, so the ball sits beside the nose (in front of a front
    # leg) instead of riding under the chest (Dec 1 floor: a ball 8-20 cm off the nose line moved ~2x faster and
    # stalled half as often as a centred one); the ball sits on the field-centre side of the robot
    # dribble_side_m is a setting (DEFAULTS)
    # vs a human: contested ball, hard roles, wide-mouth keeper, occlusion
    "contest_dv": 0.3, "contest_hold_s": 1.0, "contest_self_m": 0.15, "contest_wall_m": 0.12, "contest_tau_p": 0.05,
    "contest_near_m": 0.4, "contest_tau_s": 0.4, "contest_horizon_s": 0.5, "contest_commit_s": 0.6,
    "contest_replan_m": 0.3, "contest_replan_frac": 0.3, "press_s": 8.0,
    "hr_zone": 0.5, "hr_vin": 0.1, "hr_hold_s": 2.5, "hr_exit_v": 0.3, "hr_exit_eta": 2.0, "hr_stick_m": 0.35,
    "guard_line_m": 0.2,
    "occl_pose_s": 1.5, "occl_slow_s": 0.3, "occl_speed": 0.6, "occl_gain": 0.9, "occl_ball_s": 2.0,
    # Coach (1v1)
    "poss_in_m": 0.12, "poss_out_m": 0.35, "poss_dwell_s": 0.3,
    "first_hyst_s": 0.4, "first_hold_s": 1.5, "jockey_m": 0.75,
    # any other robot: no rams (stop distance m, braking assumed m/s^2). opp_keep_s: the one horizon for a lost robot
    # (eye.KEEP_ROBOT_S carries every fix this long): a robot seen within it is on the field, its last fix an obstacle
    # (guard, steering) and a player for the Coach; it stops itself within blind_max_m, so that fix stays fair
    "opp_stop_m": 0.45, "opp_brake": 0.8, "opp_keep_s": 4.0,
    "blind_goal_m": 0.5,    # 1v1: own tag or ball unseen > pose_turn_s within this of a goal line (by the mouth): hold
    # ... "unseen" measured from the newest fix in the frame (_hidden), plus a whole frame older than blind_goal_s (s).
    # Dec 2 floor (11 matches): camera frame age p50 0.25 s, p90 0.38, p99 0.57; 81 % of the holds came on late whole
    # frames (all ages equal), not on a hidden tag, and stopped the robots near both goals (24 % -> 0.9 % of ticks)
    "blind_goal_s": 0.6,
    # fences: a goal's posts and nets keep the robot body goal_clear_m away (owner, Dec 1: a few inches, so the keeper
    # does not snag on them); inside a margin the speed toward it shrinks by up to wall_rep_v (to 0: a guard never
    # adds a reverse); banking a ball this close to a fence
    "goal_clear_m": 0.08, "wall_rep_v": 0.2, "wall_ball_m": 0.32,
    # the body against a fence (_reach): an oriented footprint, not the robot_radius circle. A robot heading at psi
    # to the fence line needs body_half_w |cos psi| + body_half_l |sin psi| + body_margin between its centre and the
    # fence: walking along it the half-width, facing it the half-length (m; conservative until the owner measures
    # the body: chassis front 0.151 from the centre, behaviors/test_run_through_kick.py; hips +-0.084 plus the legs;
    # the old guard doc "the body reaches ~0.16 m"). Dec 2 run 20261202T105229Z: the 0.18 m circle forced a 40-45 deg
    # push into the fence for a ball on it and the robot pinned it ~80 s twice
    "body_half_w": 0.12, "body_half_l": 0.17, "body_margin": 0.02,
    # a ball on a side fence (_wall_aim): pushed along it toward the attack goal this far into the field
    # (_feasible_dir steepens it as the stage needs: ~20 deg into the fence for a ball touching it); our own end
    # fence: along it away from the mouth, this far into the field (Dec 2 run 20261202T081924Z t 58-61 s)
    "wall_along_deg": 15.0,
    # corner ball (_corner_ball): the ball surface within corner_gap_m of both fences (the ball held >= ball_radius
    # off each, _ball_in) is not pressed: the attacker stands corner_off_m (centres) off it toward the field centre,
    # facing it (a referee frees it), until the ball has moved corner_release_m from where it was caught
    # (Dec 2 run 20261202T105229Z: a 0.32 m box, a raw speed test and no memory: a ball sitting ~0.14 m clear of both
    # fences flipped corner_hold 11 times in 70 s, both robots parked)
    "corner_off_m": 0.6, "corner_gap_m": 0.05, "corner_release_m": 0.15,
    # a push planned more than wall_steep_deg into a fence the ball is near (wall_ball_m) pins it (_feasible_dir)
    "wall_steep_deg": 60.0,
    # keeper sweep (gk_sweep_v on): the ball at most gk_sweep_depth in front of our goal line (m), across the mouth,
    # the keeper within gk_sweep_reach (centres, m); the push runs gk_sweep_deg out of the goal off the goal line,
    # and no other robot may stand ahead of the ball on its first gk_sweep_len (m) within a ball + body
    "gk_sweep_depth": 0.55, "gk_sweep_reach": 0.7, "gk_sweep_deg": 10.0, "gk_sweep_len": 0.4,
    # off by default: a forward <-> backward change of a small vx (|wanted| < 0.2 m/s) waits this long at zero
    "vx_reversal_hold_s": 0.0,
    # shooting past the keeper (aim_open_m on): the keeper is the other robot nearest the attacked goal line within
    # aim_gk_m of it (m; + 0.2 to stay one) and in front of the mouth; the aim side changes only once the keeper is
    # aim_switch_m (m) over onto it: about where its body (+ a ball radius, 0.27 m) starts to cover the aim point
    # (keeper tag noise and its shuffle are a few cm)
    "aim_gk_m": 0.6, "aim_switch_m": 0.2,
    # the shot (shot_vx on, _shot): the ball within shot_range_m (m) of the attacked goal line, heading within
    # shot_deg (deg) of the push and lateral error within shot_lat (m), the surface gap under shot_gap_m (m: in
    # touch), the path ball -> goal line shot_clear_m (m) beyond a body + ball of every other robot. Release at a gap
    # over shot_gap_m + 0.05 (the ball ran ahead) or another robot within the guard floor + shot_rel_m (m; set piece
    # at the floor's ball decel, 60 seeds: 0.15, before the guard brakes, 7 goals; 0.05, 10; 0, 9); stop pushing for
    # shot_hold_s (s) or until the ball is slower than shot_roll_v (m/s)
    "shot_range_m": 1.2, "shot_deg": 15.0, "shot_lat": 0.06, "shot_gap_m": 0.10, "shot_clear_m": 0.0,
    "shot_rel_m": 0.05, "shot_hold_s": 1.0, "shot_roll_v": 0.05,
    # gait_mode gallop (_fast_gate with these thresholds every tick, _gallop). Walker, robot-measured: trot 0.35 ->
    # 0.32 m/s, 0.49 -> 0.36 (ceiling); fast 0.6 -> 0.62, 0.7 -> ~0.6. Dec 2 step trials: straight trot 6-7 deg tilt,
    # straight fast 11-13 deg (and it yaws on its own), trot arcs 5-7, a 180 deg turn in a goto 46.8; the tips came
    # from command changes, braking and turning in the fast gait. Enter the fast gait only with the aim within
    # gal_deg of the nose, |wz| <= gal_wz, >= gal_run_m to run (attacking: to the meeting point less the touch zone
    # gal_ball_out_m, so a stint lasts ~1.3 s), the ball >= gal_ball_m away (centres; the carry trots too: sim, fast
    # carries lasted 0.3-0.5 s and overran the ball), >= gal_fence_m of floor ahead of the body, no robot within
    # gal_opp_m (centres); once fast, trot again (a real slow-down) only past the wider *_out values, so it does not
    # flap. A running phase wanting >= gal_up_vx (about the trot ceiling: its own braking, curvature
    # and contact laws allow speed) is lifted to gal_vx (0.65: the fast gait walks ~0.6 m/s from 0.6 up)
    "gal_deg": 20.0, "gal_out_deg": 35.0, "gal_wz": 0.5, "gal_run_m": 0.8, "gal_run_out_m": 0.4,
    "gal_ball_m": 0.8, "gal_ball_out_m": 0.6, "gal_fence_m": 0.6, "gal_fence_out_m": 0.4,
    "gal_opp_m": 0.8, "gal_opp_out_m": 0.6, "gal_up_vx": 0.35, "gal_vx": 0.65,
    # gain scheduling (gait_mode gallop, _gait_p): while in or committing to the fast gait these replace the values
    # above / the settings, never looser than the setting (a lookahead never shorter). Fast: |vx wz| <= 0.4 (|wz| <=
    # 0.65 at 0.62 m/s; the fast gait tips when turning, big turns trot anyway), gentler speed changes (accel 0.5,
    # braking 0.6: from 0.62 m/s that plans ~0.32 m + lag, the dribble's braking law starts earlier), pure pursuit
    # 0.8 s of lookahead (1.0 m at 0.62 m/s: flatter curves), a softer touch (closing 0.45 m/s over the ball)
    "gait_tune": {"trot": {},
                  "fast": {"max_alat": 0.4, "accel_vx": 0.5, "decel_vx": 0.6, "dribble_look_s": 0.8,
                           "dribble_close": 0.45}},
}
GALLOP_PHASES = ("dr_route", "dr_chase", "goto", "return")   # phases gallop may run fast in (not the carry)


def merged(params: dict) -> dict:
    """The full parameter set the brain uses: fixed tuning, settings, then the caller's params. TUNE keys are not
    settings: the app refuses them (`ctl set` / presets: unknown parameter), so only `sim_eval --set` overrides them."""
    return {**TUNE, **DEFAULTS, **params}


def clamp(v: float, lo: float, hi: float) -> float:
    """v limited to [lo, hi]."""
    return lo if v < lo else hi if v > hi else v


ALONG = "along"   # _reach heading: walking along the fence (the half-width)


def unit(x: float, y: float) -> tuple[float, float]:
    """The unit vector along (x, y); (1, 0) for a zero vector."""
    d = math.hypot(x, y)
    return (x / d, y / d) if d > 1e-9 else (1.0, 0.0)


def seg_dist(p, q, c) -> float:
    """Distance from point c to segment p-q."""
    vx, vy = q[0] - p[0], q[1] - p[1]
    L2 = vx * vx + vy * vy
    s = 0.0 if L2 < 1e-12 else clamp(((c[0] - p[0]) * vx + (c[1] - p[1]) * vy) / L2, 0.0, 1.0)
    return math.hypot(p[0] + s * vx - c[0], p[1] + s * vy - c[1])


def to_body(pose: Pose, wx: float, wy: float) -> tuple[float, float]:
    """The field-frame vector (wx, wy) in the body frame of `pose` (x forward, y left)."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return c * wx + s * wy, -s * wx + c * wy


def shape(cmd: Cmd, prev: Cmd, dt: float, params: dict) -> Cmd:
    """The one output shaper: clamp to max_vx/vy/wz (backward vx also to max_vx_back), then rate-limit each axis from `prev` (accel_vx/vy/wz per
    second; vx and wz toward zero at decel_vx / decel_wz if set). Centripetal cap |vx wz| <= max_alat: the vx target
    shrinks to max_alat / |wz| (the bigger of the wanted and the shaped wz) and ramps there; wz is held to max_alat / |vx|
    meanwhile, so a turn at speed slows first and a speed change never jumps. Sideways speed shrinks while turning: |vy|
    <= max_vy * (1 - |wz| / vy_wz_full) (the shaped wz; vy gives way at once), and at speed (vy_vx_max on): none at
    |vx| >= vy_vx_max (the bigger of the shaped vx and its target, so a speed-up drops vy first), full below 0.8 of it. |wz| < wz_min (the robot's heading-hold
    deadband) goes out as 0 or +-wz_min (toward a turn wanted >= wz_min / 2 that way). Every reversal passes zero at
    the decel rate, and so does every stop: an all-zero command ramps like any other (Nov 30: speed steps tip the robot). An
    emergency stop never comes here: the app sends it as is and resets the ramp memory (App._decide). The caller keeps
    the returned Cmd as the next `prev`."""
    q = lambda k: params[k] if k in params else DEFAULTS[k] if k in DEFAULTS else TUNE[k]  # noqa: E731
    dt = clamp(dt, 0.0, 0.25)   # a stalled tick ramps as 0.25 s at most
    ay, aw = q("accel_vy") * dt, q("accel_wz") * dt   # largest change this tick, per axis (ax below)
    if q("decel_wz") > 0 and prev.wz * (cmd.wz - prev.wz) < 0:
        aw = q("decel_wz") * dt
    vx = clamp(cmd.vx, -min(q("max_vx"), q("max_vx_back")), q("max_vx"))
    wz_t = clamp(cmd.wz, -q("max_wz"), q("max_wz"))
    wz = prev.wz + clamp(wz_t - prev.wz, -aw, aw)
    ac = q("max_alat")
    w = max(abs(wz_t), abs(wz))
    if ac > 0 and abs(vx) * w > ac:  # turning: slow down for it first
        vx = math.copysign(ac / w, vx)
    vx_t = vx
    ax = q("accel_vx") * dt
    if q("decel_vx") > 0 and prev.vx * (vx - prev.vx) < 0:
        ax = q("decel_vx") * dt  # slowing down: the walker stops in ~0.4 s, so braking may be quicker
    vx = prev.vx + clamp(vx - prev.vx, -ax, ax)
    if ac > 0 and abs(vx * wz) > ac:  # ... and the turn waits for the speed
        wz = math.copysign(ac / abs(vx), wz)
    hh = q("wz_floor") if q("goto_db_deg") > 0 else q("wz_min")  # the robot's heading hold replaces a walking
    # |wz| < 0.1 with its own: send 0 or >= 0.1 (>= wz_floor with the heading deadband on, Brain._head_db)
    if abs(wz) < hh:  # +-wz_min toward a turn wanted >= wz_min / 2 that way; 0 otherwise (a ramp to 0 never sticks)
        wz = math.copysign(hh, wz) if wz * wz_t > 0 and abs(wz_t) >= hh / 2 else 0.0
    vym = q("max_vy") * clamp(1.0 - abs(wz) / max(1e-6, q("vy_wz_full")), 0.0, 1.0)  # turning: less sideways
    if q("vy_vx_max") > 0:  # fast: no sideways (Dec 2 run 20261202T072926Z: the 26.4 deg tilt at vx 0.79, vy -0.28)
        vym *= clamp(5.0 * (1.0 - max(abs(vx), abs(vx_t)) / q("vy_vx_max")), 0.0, 1.0)
    vy = clamp(cmd.vy, -q("max_vy"), q("max_vy"))
    vy = clamp(prev.vy + clamp(vy - prev.vy, -ay, ay), -vym, vym)
    return Cmd(vx, vy, wz, cmd.tag)


# ---- tilt throttle (laptop side, from the bridge acks' IMU tilt) ----------------------------------------------
# Run 20261128T065952Z-step kept ramping vx to 1.4 for 0.7 s after the ack tilt read 39 deg. Physics sim (MuJoCo
# harness, stock policy, 714 normal-play replicas at max_vx 1.0 incl. starts, stops, reversals, arcs, harsh
# friction/gyro): recovered spikes reach 40-51 deg and stay above 25 deg up to 0.35 s, so 25 deg held 0.5 s never
# fired (0/714); floor acks (2 Hz log, 82 robot-runs) never held > 20 deg across two samples outside a fall.
# Sim falls pitch over in 0.1-0.4 s, so this is a late catch (slow falls, rearing on the ball, a robot already
# going over), not a fall preventer: the bridge's fallen cutoff (45 deg / 0.5 s) still does the e-stop.
TILT_STOP_DEG = 25.0      # ack IMU tilt above this ...
TILT_STOP_HOLD_S = 0.5    # ... held this long (by ack time) -> zero translation
TILT_CLEAR_S = 0.5        # back below TILT_STOP_DEG this long -> commands pass again
TILT_ACK_MAX_AGE_S = 0.5  # older acks are no evidence either way


class TiltThrottle:
    """Per robot. update() with each tick's newest ack tilt; apply() zeroes vx/vy (wz kept) while active.
    No fresh tilt never starts it, and an active throttle stays until fresh readings are low again."""

    def __init__(self, deg: float = TILT_STOP_DEG, hold_s: float = TILT_STOP_HOLD_S, clear_s: float = TILT_CLEAR_S,
                 max_age_s: float = TILT_ACK_MAX_AGE_S):
        self.deg, self.hold_s, self.clear_s, self.max_age_s = deg, hold_s, clear_s, max_age_s
        self.active = False                  # translation is being zeroed
        self.tilt: float | None = None       # the last fresh reading, deg
        self._above: float | None = None     # ack time since which the tilt has been above `deg` (None: it is not)
        self._below: float | None = None     # ... since which it has been at or below it

    def update(self, now: float, tilt_deg, ack_age=None) -> bool:
        """This tick's newest ack: its tilt (deg) and age (s). Returns `active`. Anything but a finite number, or an
        ack older than max_age_s, is no reading: both timers restart and `active` stays as it was."""
        ok = isinstance(tilt_deg, (int, float)) and not isinstance(tilt_deg, bool) and math.isfinite(tilt_deg)
        age = ack_age if isinstance(ack_age, (int, float)) and not isinstance(ack_age, bool) else None
        if not ok or (age is not None and age > self.max_age_s):
            self._above = self._below = None
            return self.active
        t = now - (age or 0.0)              # the ack's own time: the same ack seen on several ticks counts once
        self.tilt = float(tilt_deg)
        if tilt_deg > self.deg:
            self._below = None
            self._above = t if self._above is None else self._above
            if t - self._above >= self.hold_s:
                self.active = True
        else:
            self._above = None
            self._below = t if self._below is None else self._below
            if self.active and t - self._below >= self.clear_s:
                self.active = False
        return self.active

    def apply(self, cmd: Cmd) -> Cmd:
        """cmd with vx = vy = 0 (wz kept, tag "tilt") while active; otherwise cmd itself."""
        if not self.active or (cmd.vx == 0.0 and cmd.vy == 0.0):
            return cmd
        return Cmd(0.0, 0.0, cmd.wz, "tilt")


class Brain:
    """One robot's decision maker: decide(world, params) -> (Cmd, dbg) each tick. Everything remembered between
    ticks is an attribute set in reset(). cfg gives the robot id and team; the Field is the live shared one.

    The path through decide: parameters (merged, _gait_p) -> own pose rolled forward to now (_predict, _steer_yaw)
    -> ball estimate (_ball_est) -> role (_role) -> that role's command (_attack_dribble or _corner_hold; _defend:
    guard, return, block, clear, sweep, jockey; _goto_test for role_mode goto) -> _pace -> _guards (_fence_guard,
    _opp_guard) -> gait choice (_fast_gate, _gallop) -> _smooth (_gait, shape) = the Cmd sent, kept in self.out.
    Two-valued states with hysteresis (reset() lists them): behind, pushing, returning, clearing, sweeping, dr_line,
    dr_spin, fast, head_on, hold_on, goto_done, corner; shot goes 0 none -> 1 strike -> 2 release -> 0."""

    def __init__(self, cfg: RobotCfg, field: Field):
        self.cfg, self.f = cfg, field
        self.reset()

    # goal x read from the live Field on every use (the app resizes it from the camera calibration)
    @property
    def own_x(self) -> float:
        return self.f.goal_center(self.cfg.team, own=True)[0]

    @property
    def att_x(self) -> float:
        return self.f.goal_center(self.cfg.team, own=False)[0]

    def reset(self) -> None:
        self.role: str | None = None   # attack | defend | goto; None before the first choice
        self.role_t = -1e9             # when the role last changed (the solo rules hold a role for a while)
        self.solo = True          # no Coach task this tick: play alone (vs a human)
        self.out = Cmd()          # the command sent last tick: every ramp starts from it
        self.last_t: float | None = None  # time of the last decide (for dt)
        self.hist: list[tuple[float, float, float, float]] = []  # commands sent (t, vx, vy, wz), for _predict
        self.blind_m = 0.0        # distance _predict rolled the pose forward from the last fix (m)
        self.blind_t = -1e9       # capture time of the fix whose blind walk hit blind_max_m (stopped until a newer one)
        self.pose_age = 0.0       # s since our pose's capture (this tick)
        self.behind = False       # behind the ball for the push (|phi| > behind_cone_deg, 15 deg less to stay)
        self.orbit_side = 0.0     # which way round the ball (_route), +-1; kept until side_until
        self.side_until = -1e9
        self.goto_done = False    # goto: inside goto_tol_m (2x to stay)
        self.pushing = False      # on the shot line at the ball (_clear_push) / carrying it (dribble)
        self.returning = False    # defender walking back to its point (_defend)
        self.clearing = False     # keeper clearing a slow ball in front of goal (_defend)
        self.sweeping, self.sweep_sg = False, 0.0  # keeper sweep on, and its latched side (+-1 = toward +-y)
        self.fast = False         # commanding the walker's fast gait (vx >= gait_hi)
        self.upshift_t = -1e9     # earliest time the next up-shift is allowed
        self.fast_t = -1e9        # start of the current fast stint
        self.want_fast_t = None   # since when the want has been >= gait_hi (None = not now)
        self.slow = False         # this tick's want carries a real slow-down (guard, ball close, arrival, spin)
        self.gait_note = None     # this tick's gait commitment event: "held" / "forced" / "gated" (dbg "gait")
        self.gate_why = None      # this tick's fast-gait entry gate block reason (None = clear or gate off)
        self.gait_forced = 0      # fast stints cut short by a real slow-down since reset
        self.dr_a = 0.0           # dribble: commanded vx acceleration (jerk-limited)
        self.dr_v = 0.0           # dribble: its own planned vx (the ramp's state; guards trim the output, not this)
        self.dr_bv: tuple | None = None  # dribble: filtered ball velocity
        self.dr_P: tuple | None = None   # dribble: filtered meeting point
        self.dr_t = -1e9          # dribble: time of the last update
        self.deflects = 0         # dribble: ball deflections seen since reset (sim_eval)
        self.dr_line = False      # dribble: line mode (heading on the push direction, lateral error by vy)
        self.dr_spin = False      # dribble: turning on the spot (spin_deg on: entered above it, left below spin_out_deg)
        self.dr_side = 0.0        # dribble: latched side of the ball line we walk on (+1 = +n), _dr_side
        self.dr_sg, self.dr_flip_t = 0.0, None  # turn commitment: committed direction, start of a pending reversal
        self.vx_sg, self.vx_flip_t = 0.0, None  # vx direction last sent, start of a pending reversal (_smooth)
        self.fenced = False       # the fence guard changed this tick's command
        self.yf, self.yf_t = None, -1e9  # steering heading (low-passed yaw, _steer_yaw) and its time
        self.head_on = False      # heading deadband: turning (error went above 2 goto_db_deg, not yet below it)
        self.corner: tuple | None = None   # a corner ball, where it was caught (_corner_ball)
        self.bs: list | None = None  # contest: smoothed ball (x, y, vx, vy) at observation time bs_tobs
        self.bs_tobs = -1e9
        self.bs_hist: list = []      # contest: recent raw observations (t, x, y, vx, vy)
        self.bs_odd = 0              # contest: consecutive frames the rolling model could not explain
        self.bs_touch_t = -1e9       # contest: last foreign touch (brain time)
        self.bs_self_t = -1e9        # contest: last time our robot was at the ball ...
        self.bs_self_u = (1.0, 0.0)  # ... and the direction from it to the ball then
        self.touches = 0             # contest: foreign touches seen since reset (sim_eval)
        self.bc: tuple | None = None  # contest: committed target point, set at bc_t
        self.bc_t = -1e9
        self.b_state, self.b_press = "free", False  # this tick's ball state, opponent pressure
        self.hold_goal = False       # defend at the goal centre (ball not visible)
        self.b_raw: tuple | None = None  # contested: the raw (B, bv), for the goalie
        self.guard_yaw = 0.0         # wide-mouth goalie: the sideways heading chosen (+-pi/2)
        self.clear_sw_t = -1e9       # wide-mouth goalie: last clear <-> guard switch
        self.jk: tuple | None = None  # coach: low-passed shadow point J (x, y, t)
        self.hold_on = False         # defender hold: moving to its point (started at hold_vmin, until inside hold_db_m)
        self.ot: dict = {}           # other robots: id -> (t, x, y, vx, vy) last fix and low-passed velocity
        self.aim_side = 0.0          # aim_open_m: side of the attacked mouth away from its keeper (+-1 = +-y; 0 none)
        self.shot, self.shot_t = 0, -1e9  # shot_vx: 0 none, 1 strike, 2 release (since shot_t) (_shot)
        self.bh: list = []           # gk_lag_s: recent ball estimates (t, B, bv) for the keeper's positioning
        self._wk, self._wl = None, []  # fence / net segments (_walls) and the field + margins they were built for

    # ------------------------------------------------------------------ entry
    def decide(self, world: World, params: dict) -> tuple[Cmd, dict]:
        """One tick for this robot. world: the latest World (world.t = now; poses and ball carry capture times).
        params: the live settings, plus per call the Coach's coach_* keys or goto_x / goto_y / goto_yaw.
        Returns (Cmd in the body frame, already limited and ramped by _smooth: send it as is, or call sent() with
        what went out instead; the dbg dict). When there is nothing to act on it returns a ramped stop: own pose
        missing or too old (pose_stale_s; solo occl_pose_s if longer), the blind walk past blind_max_m, the ball
        lost (solo, with a ball seen before: guard the goal centre instead), or 1v1 by a goal with our tag or the
        ball hidden."""
        p = self._gait_p(merged(params))
        t = world.t
        dt = 1.0 / p.get("loop_hz", 30) if self.last_t is None else clamp(t - self.last_t, 0.0, 0.25)
        self.last_t = t
        task = p.get("coach_task")
        self.solo, self.fenced, self.slow = not task, False, False
        gated = p["fast_gate_deg"] > 0 or p["gait_mode"] == "gallop"
        self.gate_why = "nodata" if gated else None  # (_fast_gate clears it on the play paths)
        me = world.robots.get(self.cfg.id)
        dr_s = p["occl_pose_s"] if self.solo else 0.0  # own tag hidden: keep playing this long (vs a human)
        if me is None or t - me.t > max(p["pose_stale_s"], dr_s):  # own tag lost: an ordinary stop, ramped
            self.pushing, self.pose_age = False, math.inf if me is None else t - me.t
            dbg = {"role": "idle", "phase": "pose_stale", "target": None}
            if self.solo:
                dbg["occluded"] = "pose"
            return self._smooth(Cmd.stop("pose_stale"), dt, p, t), dbg
        self.pose_age = t - me.t
        # own tag hidden: under pressure (a human next to us) slow down from occl_slow_s; otherwise keep the
        # full-speed prediction up to pose_stale_s and slow only after that
        pose_hid = dr_s > 0 and t - me.t > p["occl_slow_s"] and p["role_mode"] != "goto"
        pose_occ = pose_hid and (self.b_press or t - me.t > p["pose_stale_s"])
        pose = self._predict(me.pose, me.t, t, p, p["occl_gain"] if pose_occ else 1.0)
        pose = Pose(pose.x, pose.y, self._steer_yaw(pose.yaw, t, p))  # position as predicted, heading low-passed
        if self.blind_m > p["blind_max_m"] or me.t <= self.blind_t:  # walked blind far enough: stop until a new fix
            self.blind_t, self.pushing = max(self.blind_t, me.t), False
            return self._smooth(Cmd.stop("pose_stale"), dt, p, t), {
                "role": "idle", "phase": "pose_stale", "target": None, "occluded": "pose", "blind": 1}
        others = [o.pose for k, o in world.robots.items()   # steering round them (_repel); the guard uses _movers
                  if k != self.cfg.id and t - o.t < p["opp_keep_s"]]
        self._open_side(others, p)
        if p["role_mode"] == "goto":  # walks (kickoff spot, warm-up, celebrate): the same guards as play
            self.role, self.pushing = "goto", False
            want, dbg = self._goto_test(pose, others, p)
            want = self._guards(pose, want, dbg, world, t, p)
            self._fast_gate(pose, dbg, None, others, p)
            want = self._gallop(want, dbg, p)
            cmd = self._smooth(want, dt, p, t)
            dbg.update(role="goto", pose=[round(pose.x, 3), round(pose.y, 3), round(pose.yaw, 3)])
            self._gait_dbg(dbg)
            return cmd, dbg
        est = self._ball_est(world.ball, pose, t, p)
        occ = "+".join(k for k, v in (("pose", pose_hid), ("ball", self.b_state in ("occluded", "lost"))) if v)
        self.hold_goal = False
        if est is None and self.solo and p["role_mode"] in ("auto", "defend") and self.bs is not None:
            # ball unseen too long (under the human?): never stand still, guard the goal centre
            if self.role != "defend":
                self.role_t = t
            self.role, self.hold_goal = "defend", True
            want, dbg = self._defend(pose, (self.bs[0], self.bs[1]), (0.0, 0.0), others, p, t)
            want = self._occ_scale(self._guards(pose, want, dbg, world, t, p), pose_occ, p)
            self._fast_gate(pose, dbg, None, others, p)
            want = self._gallop(want, dbg, p)
            cmd = self._smooth(want, dt, p, t)
            dbg.update(role="defend", phase="hold_goal", occluded=occ, ball_state="lost",
                       pose=[round(pose.x, 3), round(pose.y, 3), round(pose.yaw, 3)])
            self._gait_dbg(dbg)
            return cmd, dbg
        if est is None:
            self.pushing = False
            cmd = self._smooth(Cmd(0.0, 0.0, 0.0, "ball_lost"), dt, p, t)
            dbg = {"role": self.role or "idle", "phase": "ball_lost_hold", "target": None}
            if self.solo:
                dbg["occluded"] = occ
            return cmd, dbg
        B, bv = est
        if p["gk_lag_s"] > 0:  # the keeper's delayed view (_gk_ball): the ball it would play, every tick
            self.bh = [h for h in self.bh if h[0] >= t - p["gk_lag_s"] - 0.5] + [(t, *(self.b_raw or est))]
        if self.b_state == "contested":  # someone else is playing it: short predictions, no deflection snaps
            p = {**p, "dribble_horizon_s": min(p["dribble_horizon_s"], p["contest_horizon_s"]), "dribble_cone_deg": 180}
        role, info = self._role(pose, B, t, p, bv)
        self.hold_goal = role == "defend" and self.b_state == "occluded"
        if role == "attack":
            self.returning = self.clearing = self.sweeping = False
            if self._corner_ball(B, p):
                want, dbg = self._corner_hold(pose, B, others, p)
            else:
                want, dbg = self._attack_dribble(pose, B, bv, others, p, t, dt)
        else:
            Bd, bvd = self.b_raw or (B, bv)
            want, dbg = self._defend(pose, Bd, bvd, others, p, t)
            if self.solo and not dbg["phase"].startswith("clear"):  # the dribble turn commitment, also
                want = Cmd(want.vx, want.vy, self._turn_commit(want.wz, False, t, p), want.tag)  # for the goalie
        f = self.f
        if (not self.solo and abs(pose.x) > f.length / 2 - p["blind_goal_m"] and abs(pose.y) < f.goal_width / 2 + 0.3
                and (world.ball is None or self._hidden(me.t, world, t, p) or self._hidden(world.ball.t, world, t, p))):
            # at a goal the frame and net hide tags and the ball (Dec 1 floor): hold still (ramped) until seen again
            want, dbg["blind"] = Cmd(0.0, 0.0, 0.0, "blind"), "goal"
        if dbg["phase"] != "return" and not dbg["phase"].startswith("dr_"):
            want = self._pace(pose, B, want, p)
        want = self._occ_scale(self._guards(pose, want, dbg, world, t, p, B), pose_occ, p)
        if dbg["phase"] == "guard" and p["gk_accel_vx"] > p["accel_vx"]:
            p = {**p, "accel_vx": p["gk_accel_vx"], "decel_vx": max(p["decel_vx"], p["gk_accel_vx"])}
        self._fast_gate(pose, dbg, B if role == "attack" else None, others, p, B)
        want = self._gallop(want, dbg, p)
        cmd = self._smooth(want, dt, p, t)
        if self.sweeping and role != "attack":   # the sweep's hard guard holds on the shaped command too
            cmd = self._sweep_guard(pose, B, cmd)
            self.sent(cmd)
        dbg.update(role=role, pose=[round(pose.x, 3), round(pose.y, 3), round(pose.yaw, 3)],
                   ball=[round(B[0], 3), round(B[1], 3)], **info)
        self._gait_dbg(dbg)
        if role == "defend" and task and self.jk:  # Play screen: the shadow line ball -> J
            dbg["shadow"] = [[round(B[0], 3), round(B[1], 3)], [round(self.jk[0], 3), round(self.jk[1], 3)]]
        if self.solo:
            dbg["occluded"] = occ
            dbg["ball_state"] = self.b_state
        return cmd, dbg

    def _guards(self, pose: Pose, want: Cmd, dbg: dict, world: World, t: float, p: dict, ball=None) -> Cmd:
        """Safety on every walking command, any role and goto: the fence guard, then no rams on any other robot on
        the field (with or without a Coach task; `ball` = our ball estimate, for a ball between the two)."""
        w0 = want.vx
        want, self.fenced = self._fence_guard(pose, want, p)  # (a fence guard's command passes the reversal hold)
        if self.fenced:
            dbg["fence"] = 1
        near, vel = self._movers(world, t, p)
        want = self._opp_guard(pose, want, near, p, vel, ball) if near else want
        self.slow |= want.vx < w0 - 1e-6   # a guard slowed us: a real slow-down for the gait commitment
        return want

    def sent(self, cmd: Cmd) -> None:
        """Tell the brain what actually went to the robot when the caller overrode it (stale stop,
        teleop, shaping): the next ramp starts from there and pose prediction uses it."""
        self.out = cmd
        if self.hist:
            self.hist[-1] = (self.hist[-1][0], cmd.vx, cmd.vy, cmd.wz)

    def _goto_test(self, pose: Pose, others, p: dict):
        """role_mode goto: walk to (goto_x, goto_y) with the play controller, then face goto_yaw."""
        tgt = (float(p.get("goto_x", 0.0)), float(p.get("goto_y", 0.0)))
        yaw = p.get("goto_yaw")
        yaw = float(yaw) if isinstance(yaw, (int, float)) and math.isfinite(yaw) else None
        d = math.hypot(tgt[0] - pose.x, tgt[1] - pose.y)
        tol = p["goto_tol_m"]
        self.goto_done = d < (2 * tol if self.goto_done else tol)
        dbg = {"phase": "goto", "target": [round(tgt[0], 3), round(tgt[1], 3)], "dist": round(d, 3), "done": False}
        if not self.goto_done:
            return self._goto(pose, tgt, p, p["max_vx"], others, slow_r=0.3, allow_back=True, tag="goto"), dbg
        err = 0.0 if yaw is None else wrap(yaw - pose.yaw)
        if abs(err) > math.radians(p["goto_yaw_tol_deg"]):
            dbg["phase"] = "goto_turn"
            return Cmd(0.0, 0.0, p["k_turn"] * err, "goto_turn"), dbg
        dbg.update(phase="goto_done", done=True)
        return Cmd.stop("goto_done"), dbg

    # ------------------------------------------------------------------ state estimation
    def _predict(self, pose: Pose, t_obs: float, t: float, p: dict, gain: float = 1.0) -> Pose:
        """Roll the observed pose forward by commands executed after the camera saw it (translation x gain:
        dead reckoning through a long tag dropout uses the walker's measured gain). The fast gait walks
        fast_yaw_bias_deg off its tag heading: steer by the walking direction. Sets blind_m = the path walked."""
        lag = p["act_lag_s"]
        self.hist = [hc for hc in self.hist if hc[0] > t - 2.0]
        fb, fv = math.radians(p["fast_yaw_bias_deg"]), p["fast_yaw_vx"]

        def bias(vx):
            return fb if fb and vx > fv else 0.0

        self.blind_m = 0.0
        if not self.hist:
            return Pose(pose.x, pose.y, wrap(pose.yaw + bias(self.out.vx))) if fb else pose
        x, y, yaw = pose.x, pose.y, pose.yaw
        # a command acts act_lag_s after it was sent: those sent in [lo, hi] moved the robot between capture and now
        lo, hi = t_obs - lag, t - lag
        v_now = self.hist[0][1]
        for i, (ti, vx, vy, wz) in enumerate(self.hist):
            if ti <= hi:
                v_now = vx
            tj = self.hist[i + 1][0] if i + 1 < len(self.hist) else t
            seg = min(tj, hi) - max(ti, lo)
            if seg <= 0:
                continue
            ym = yaw + 0.5 * wz * seg + bias(vx)   # heading at the middle of this command's stretch (walking direction)
            c, s = math.cos(ym), math.sin(ym)
            x += (c * vx - s * vy) * seg * gain
            y += (s * vx + c * vy) * seg * gain
            yaw += wz * seg
            self.blind_m += math.hypot(vx, vy) * seg * gain
        return Pose(x, y, wrap(yaw + bias(v_now)))

    def _steer_yaw(self, yaw: float, t: float, p: dict) -> float:
        """The heading every steering law uses: the predicted yaw low-passed with time constant yaw_tau_s, rolled on
        between ticks by the turn the walker is executing now (the command sent act_lag_s ago), so a commanded turn
        is followed without lag and only the tag's frame-to-frame noise is smoothed (Dec 1 floor: raw tag yaw ~7 deg
        std about its 0.5 s mean, 3-6 deg frame jumps; the commanded wz derivative flipped sign 5-10 times a second).
        Positions (and _predict's own position roll-forward) use the raw yaw. Restarts after a 0.5 s gap.
        yaw_tau_s 0 = off."""
        tau = p["yaw_tau_s"]
        if tau <= 0 or self.yf is None or t - self.yf_t > 0.5:
            self.yf = yaw if tau > 0 else None
        else:
            h = t - self.yf_t
            lagged = [hc[3] for hc in self.hist if hc[0] <= t - p["act_lag_s"]]
            pred = self.yf + (lagged[-1] if lagged else 0.0) * h
            self.yf = wrap(pred + h / (tau + h) * wrap(yaw - pred))
        self.yf_t = t
        return yaw if self.yf is None else self.yf

    # ------------------------------------------------------------------ ball: contested model, occlusion
    def _ball_est(self, ball, pose: Pose, t: float, p: dict):
        """(B, bv) for this tick, or None when the ball is lost; sets self.b_state (free / contested / occluded /
        lost) and self.b_press. With a Coach task this is the plain estimate: the last observation led linearly by
        its velocity for up to ball_lead_max_s.
        Vs a human (solo): the ball is contested when someone else touches it, i.e. over ~0.2 s its velocity changed
        by more than contest_dv (or it moved 0.25 m off the prediction) on two frames in a row, not a wall bounce and
        not explained by our own touch; also a ball back from > 0.3 s hidden far off the model. Contested lasts
        contest_hold_s after the last touch: alpha-beta smoothed ball, short horizons, committed target (_commit).
        "Pressure" = a foreign touch within press_s. Ball hidden: kept (frozen if contested, rolled on if free) up
        to occl_ball_s."""
        f = self.f
        self.b_raw = None
        if ball is None:
            self.b_state = "lost"
            return None
        age = t - ball.t
        soft = p["ball_lead_max_s"]
        h = clamp(age, 0.0, soft)
        plain = ((clamp(ball.x + ball.vx * h, -f.length / 2, f.length / 2),
                  clamp(ball.y + ball.vy * h, -f.width / 2, f.width / 2)), (ball.vx, ball.vy))
        if not self.solo:
            self.b_state = "free" if age <= p["ball_stale_s"] else "lost"
            return plain if age <= p["ball_stale_s"] else None
        if math.hypot(pose.x - ball.x, pose.y - ball.y) - f.ball_radius - f.robot_radius < p["contest_self_m"]:
            self.bs_self_t = t  # our own touches are not the opponent's: they push the ball away from us
            self.bs_self_u = unit(ball.x - pose.x, ball.y - pose.y)
        if self.bs is None or ball.t > self.bs_tobs + 1e-9:
            self._ball_obs(ball, t, p)
        # state as of the last observation (frozen while the ball is hidden)
        t_ref = min(t, ball.t + soft + 0.2)
        contested = t_ref - self.bs_touch_t < p["contest_hold_s"]
        self.b_press = t_ref - self.bs_touch_t < p["press_s"]
        x, y, vx, vy = self.bs
        if age <= soft:
            if not contested:
                self.b_state = "free"
                return plain
            self.b_state = "contested"
            self.b_raw = plain  # the goalie tracks the raw ball: lag costs saves, jitter on the line costs nothing
            return self._commit(self._ball_at((x, y), (vx, vy), h, p), pose, t, p), (vx, vy)
        if age > p["occl_ball_s"]:
            self.b_state = "lost"
            return None
        self.b_state = "occluded"
        if contested:  # hidden while someone plays it: keep the committed point, no velocity
            return (self.bc or (x, y)), (0.0, 0.0)
        sp = math.hypot(vx, vy)  # free: it keeps rolling as the model says
        ns = max(0.0, sp - p["ball_decel"] * age)
        return self._ball_at((x, y), (vx, vy), age, p), ((vx * ns / sp, vy * ns / sp) if sp > 1e-6 else (0.0, 0.0))

    def _ball_obs(self, ball, t: float, p: dict) -> None:
        """New ball observation: alpha-beta smoothing and the foreign-touch test (velocity change over ~0.2 s that
        the rolling model can't explain, two frames in a row, away from walls and our own touches)."""
        f = self.f
        m = (ball.t, ball.x, ball.y, ball.vx, ball.vy)
        if self.bs is None or ball.t - self.bs_tobs > 1.0:
            self.bs, self.bs_tobs, self.bs_hist, self.bs_odd = [ball.x, ball.y, ball.vx, ball.vy], ball.t, [m], 0
            return
        dt = max(1e-3, ball.t - self.bs_tobs)
        x, y, vx, vy = self.bs
        px, py = self._ball_at((x, y), (vx, vy), dt, p)
        sp = math.hypot(vx, vy)
        k = max(0.0, sp - p["ball_decel"] * dt) / sp if sp > 1e-6 else 0.0
        kp, kv = dt / (p["contest_tau_p"] + dt), dt / (p["contest_tau_s"] + dt)
        self.bs = [px + kp * (ball.x - px), py + kp * (ball.y - py),
                   k * vx + kv * (ball.vx - k * vx), k * vy + kv * (ball.vy - k * vy)]
        self.bs_tobs = ball.t
        self.bs_hist = [o for o in self.bs_hist if o[0] > ball.t - 0.5] + [m]
        if dt > 0.3:  # back after a gap (hidden): somewhere the rolling model can't explain -> it was played
            if (math.hypot(ball.x - px, ball.y - py) > 0.3 or math.hypot(ball.vx - k * vx, ball.vy - k * vy) > p["contest_dv"]) \
                    and min(f.length / 2 - abs(ball.x), f.width / 2 - abs(ball.y)) > f.ball_radius + p["contest_wall_m"]:
                self.touches += 1
                self.bs_touch_t, self.bs_odd = t, 2
            return
        old = None
        for o in self.bs_hist:
            if o[0] <= ball.t - 0.15:
                old = o
        if old is None:
            return
        to, ox, oy, ovx, ovy = old
        d = ball.t - to
        osp = math.hypot(ovx, ovy)
        ko = max(0.0, osp - p["ball_decel"] * d) / osp if osp > 1e-6 else 0.0
        res = math.hypot(ball.vx - ko * ovx, ball.vy - ko * ovy)
        ex, ey = self._ball_at((ox, oy), (ovx, ovy), d, p)
        pres = math.hypot(ball.x - ex, ball.y - ey)
        wm = f.ball_radius + p["contest_wall_m"]
        dvx, dvy = ball.vx - ko * ovx, ball.vy - ko * ovy
        wall = False  # a bounce: near a wall, and the change is along that wall's normal
        for o in self.bs_hist:
            if o[0] >= to:
                if f.length / 2 - abs(o[1]) < wm and abs(dvx) > 0.8 * res:
                    wall = True
                if f.width / 2 - abs(o[2]) < wm and abs(dvy) > 0.8 * res:
                    wall = True
        mine = t - self.bs_self_t <= 0.4 and dvx * self.bs_self_u[0] + dvy * self.bs_self_u[1] > 0.5 * res
        odd = (res > p["contest_dv"] or pres > 0.25) and not wall and not mine
        self.bs_odd = self.bs_odd + 1 if odd else 0
        if self.bs_odd >= 2:
            self.touches += self.bs_odd == 2
            self.bs_touch_t = t

    def _commit(self, Bs, pose: Pose, t: float, p: dict):
        """Contested target point: moves only on a large change (scaled by our distance), at most every
        contest_commit_s unless the change is twice the threshold."""
        gap = math.hypot(pose.x - Bs[0], pose.y - Bs[1]) - self.f.ball_radius - self.f.robot_radius
        thr = clamp(p["contest_replan_frac"] * gap, 0.05, p["contest_replan_m"])
        jump = math.inf if self.bc is None else math.hypot(Bs[0] - self.bc[0], Bs[1] - self.bc[1])
        if (gap < p["contest_near_m"] or jump > 2 * thr or (jump > thr and t - self.bc_t >= p["contest_commit_s"])
                or t - self.bc_t > 3.0):  # at the ball: play it live
            self.bc, self.bc_t = Bs, t
        return self.bc

    @staticmethod
    def _hidden(t_fix: float, world: World, t: float, p: dict) -> bool:
        """The blind-goal hold's test for a fix taken at t_fix: the camera sees past it (newer fixes in this world by
        more than pose_turn_s), or the whole frame is older than blind_goal_s (a camera stall). A late frame (every
        tag and the ball equally old) is latency, which _predict rolls forward as anywhere else on the field."""
        new = max([o.t for o in world.robots.values()] + ([world.ball.t] if world.ball is not None else []))
        return new - t_fix > p["pose_turn_s"] or t - new > p["blind_goal_s"]

    def _occ_scale(self, want: Cmd, pose_occ: bool, p: dict) -> Cmd:
        """Own tag missing: carry on with the dead-reckoned plan at occl_speed."""
        if not pose_occ:
            return want
        k = p["occl_speed"]
        self.slow = True
        return Cmd(want.vx * k, want.vy * k, want.wz * k, want.tag)

    # ------------------------------------------------------------------ ball prediction
    def _ball_at(self, B, bv, h: float, p: dict):
        """Ball position after h seconds: straight line, constant rolling deceleration, kept on the field."""
        sp = math.hypot(bv[0], bv[1])
        if sp < 1e-6 or h <= 0:
            return B
        a = max(1e-6, p["ball_decel"])
        h = min(h, sp / a)
        s = (sp * h - 0.5 * a * h * h) / sp
        f, r = self.f, self.f.ball_radius
        return (clamp(B[0] + bv[0] * s, -f.length / 2 + r, f.length / 2 - r),
                clamp(B[1] + bv[1] * s, -f.width / 2 + r, f.width / 2 - r))

    def _arrival(self, B, bv, x_line: float, p: dict):
        """(seconds, y) when the decelerating ball crosses x = x_line, or (inf, None) if it stops first."""
        if abs(bv[0]) < 1e-6 or (x_line - B[0]) * bv[0] <= 0:
            return math.inf, None
        sp = math.hypot(bv[0], bv[1])
        L = (x_line - B[0]) / bv[0] * sp  # path length to the line
        a = max(1e-6, p["ball_decel"])
        disc = sp * sp - 2 * a * L
        if disc < 0:
            return math.inf, None
        return (sp - math.sqrt(disc)) / a, B[1] + bv[1] * (x_line - B[0]) / bv[0]

    # ------------------------------------------------------------------ roles
    def _reach_first(self, pose: Pose, B, bv, T: float, p: dict) -> bool:
        """Can we stand behind the ball on its way to our goal at least solo_reach_s (0 once we are already
        attacking) before it gets there, and >= 0.5 s before it reaches our goal line?"""
        if pose is None or T == math.inf:
            return False
        margin = 0.0 if self.role == "attack" else p["solo_reach_s"]
        tau = 0.1
        while tau <= T - 0.5:
            Q = self._ball_at(B, bv, tau, p)
            if self._dr_eta(pose, Q, self._dr_dir(Q, p), p) + margin <= tau:
                return True
            tau += 0.1
        return False

    def _solo_role(self, B, bv, p: dict, pose: Pose | None = None) -> str:
        """One robot vs a human: defend while the ball threatens our goal, attack otherwise (also attack a
        threatening ball we can reach first)."""
        s = 1.0 if self.own_x > 0 else -1.0
        depth = abs(self.own_x) - s * B[0]
        approach = s * bv[0]
        vmin = p["solo_def_vmin"] * (0.5 if self.role == "defend" else 1.0)
        in_third = depth < p["solo_third"] * self.f.length
        if approach > vmin:
            T, y = self._arrival(B, bv, self.own_x, p)
            on_target = y is not None and abs(y) < self.f.goal_width / 2 + p["solo_def_margin"]
            if on_target and (T <= p["solo_def_horizon_s"] or in_third):
                return "attack" if self._reach_first(pose, B, bv, T, p) else "defend"
        if in_third and approach > -vmin and math.hypot(bv[0], bv[1]) > vmin:
            T, _y = self._arrival(B, bv, self.own_x, p)
            return "attack" if self._reach_first(pose, B, bv, T, p) else "defend"  # moving (not away) in our third
        return "attack"

    def _hard_role(self, pose: Pose, B, bv, t: float, p: dict) -> tuple[str, str]:
        """Solo roles under opponent pressure, ball-only signals, with commitment (table in notes/brain.md):
        defend when a shot is predicted at our mouth, or the ball is in our zone (hr_zone x length from our goal
        line) and contested or moving at us (> hr_vin); stay defending >= hr_hold_s and until the ball is in the
        opponent half, or free, slow and reachable. A contested ball we are fighting for is not left.
        Returns (role, reason)."""
        f = self.f
        s = 1.0 if self.own_x > 0 else -1.0
        gl = abs(self.own_x)
        depth, rdepth = gl - s * B[0], gl - s * pose.x  # ball / robot distance from our goal line
        approach, sp = s * bv[0], math.hypot(bv[0], bv[1])
        contested = self.b_state == "contested" or (self.b_state == "occluded" and t - self.bs_touch_t < p["contest_hold_s"] + 1.0)
        T, y = self._arrival(B, bv, self.own_x, p)
        shot = (approach > p["solo_def_vmin"] and y is not None and abs(y) < f.goal_width / 2 + p["solo_def_margin"]
                and T <= p["solo_def_horizon_s"])
        if self.role == "defend":
            if t - self.role_t < p["hr_hold_s"]:
                return "defend", "def_hold"
            if depth > f.length / 2 + 0.1 and not shot:
                return "attack", "opp_half"
            if (not contested and sp < p["hr_exit_v"] and approach < 0.5 * p["solo_def_vmin"]
                    and self._dr_eta(pose, B, self._dr_dir(B, p), p) <= p["hr_exit_eta"]):
                return "attack", "free_reach"
            return "defend", "def_stay"
        if shot:
            if not contested and self._reach_first(pose, B, bv, T, p):
                return "attack", "meet_shot"
            return "defend", "shot"
        if depth < p["hr_zone"] * f.length and (contested or approach > p["hr_vin"]):
            gap = math.hypot(pose.x - B[0], pose.y - B[1]) - f.ball_radius - f.robot_radius
            if self.role == "attack" and gap < p["hr_stick_m"] and rdepth < depth + 0.1:
                return "attack", "stick"  # on the ball and goal-side of it: keep fighting for it
            if not contested and (self._reach_first(pose, B, bv, T, p) or (
                    rdepth < depth - 0.1 and self._dr_eta(pose, B, self._dr_dir(B, p), p) <= p["hr_exit_eta"])):
                return "attack", "reach"  # a free ball we get to first (or meet head-on from goal-side)
            if self.role == "attack" and t - self.role_t < p["solo_hold_s"]:
                return "attack", "att_hold"
            return "defend", "zone"
        return "attack", "attack"

    def _role(self, pose: Pose, B, t: float, p: dict, bv=(0.0, 0.0)):
        """(role, info for dbg). role_mode attack / defend: that role. A Coach task: attack plays the ball, any
        other task defends. Alone: under pressure (a foreign touch within press_s) _hard_role decides and is
        followed at once; otherwise _solo_role, changed at most every solo_hold_s."""
        mode = p["role_mode"]
        if mode in ("attack", "defend"):
            self.role = mode
            return mode, {}
        task = p.get("coach_task")
        if task:  # the Coach decided for both robots: attack plays the ball, the rest shadow
            want = "attack" if task == "attack" else "defend"
            if want != self.role:
                self.role, self.role_t = want, t
            return self.role, {"task": task, "intent": p.get("coach_why", ""), "adv": p.get("coach_adv"),
                               "possession": p.get("coach_poss")}
        if self.b_press:
            want, why = self._hard_role(pose, B, bv, t, p)
            if want != self.role:
                self.role, self.role_t = want, t
            return self.role, {"solo": 1, "rule": why}
        want = self._solo_role(B, bv, p, pose)
        if want != self.role and (self.role is None or t - self.role_t >= p["solo_hold_s"]):
            self.role, self.role_t = want, t
        return self.role, {"solo": 1}

    # ------------------------------------------------------------------ fences
    # One boundary for every role: fence segments (side fences, the end fence beside each mouth) keep the robot
    # centre wall_margin_m away; each goal (mouth + net, goal_depth behind the line) is open space whose nets keep
    # it robot_radius + goal_clear_m away. The posts are segment ends shared by fence and net: the larger margin.
    def _walls(self, p: dict):
        """[(ax, ay, bx, by, nx, ny, margin, is_fence)]: each fence / net segment, its inward unit normal, the centre
        margin, and True for a fence (the body footprint applies, _margin) / False for a goal net. Rebuilt only when
        the field size or the margins change."""
        f = self.f
        m, g = max(p["field_margin"], p["wall_margin_m"]), f.robot_radius + p["goal_clear_m"]
        key = (f.length, f.width, f.goal_width, f.goal_depth, m, g)
        if key != self._wk:
            hl, hw, gw, gd = f.length / 2, f.width / 2, f.goal_width / 2, max(0.0, f.goal_depth)
            W = [(-hl, -hw, hl, -hw, 0.0, 1.0, m, True), (-hl, hw, hl, hw, 0.0, -1.0, m, True)]
            for s in (-1.0, 1.0):
                bx = s * (hl + gd)
                W += [(s * hl, gw, s * hl, hw, -s, 0.0, m, True), (s * hl, -gw, s * hl, -hw, -s, 0.0, m, True),
                      (s * hl, gw, bx, gw, 0.0, -1.0, g, False), (s * hl, -gw, bx, -gw, 0.0, 1.0, g, False),
                      (bx, -gw, bx, gw, -s, 0.0, g, False)]
            self._wk, self._wl = key, W
        return self._wl

    @staticmethod
    def _reach(h, nx: float, ny: float, p: dict) -> float:
        """Centre clearance the body needs from a fence with inward normal (nx, ny), heading h (unit vector; ALONG =
        walking along it): body_half_w |cos psi| + body_half_l |sin psi| + body_margin, psi = heading to the line."""
        if h is ALONG:
            return p["body_half_w"] + p["body_margin"]
        return (p["body_half_w"] * abs(h[0] * ny - h[1] * nx) + p["body_half_l"] * abs(h[0] * nx + h[1] * ny)
                + p["body_margin"])

    def _margin(self, w, h, p: dict) -> float:
        """Centre margin from segment w: a fence with a heading h is the body footprint (_reach); a fence without one
        (a target, heading unknown) wall_margin_m; a goal net or post robot_radius + goal_clear_m."""
        return self._reach(h, w[4], w[5], p) if h is not None and w[7] else w[6]

    def _ball_in(self, B):
        """The ball centre kept where a ball can be: >= ball_radius off every fence (the camera puts a ball on the
        fence up to ~0.08 m beyond that, run 20261202T105229Z); goal mouths are open."""
        f = self.f
        hl, hw, br = f.length / 2, f.width / 2, f.ball_radius
        x, y = B[0], clamp(B[1], -(hw - br), hw - br)
        if abs(y) >= f.goal_width / 2:
            x = clamp(x, -(hl - br), hl - br)
        return (x, y)

    @staticmethod
    def _seg(x: float, y: float, w) -> tuple[float, float, float]:
        """(distance, inward unit normal) from (x, y) to segment w: signed (< 0 = beyond it) along the segment,
        radial at its ends (a post is a point to walk round)."""
        ax, ay, bx, by, nx, ny = w[:6]
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        t = ((x - ax) * ex + (y - ay) * ey) / L2 if L2 > 1e-12 else 0.0
        if 0.0 < t < 1.0:
            return (x - ax) * nx + (y - ay) * ny, nx, ny
        cx, cy = (bx, by) if t >= 1.0 else (ax, ay)
        d = math.hypot(x - cx, y - cy)
        return (d, (x - cx) / d, (y - cy) / d) if d > 1e-9 else (0.0, nx, ny)

    def _area(self, q):
        """Nearest point of the walkable area: the field rectangle or a goal box behind its mouth."""
        f = self.f
        hl, hw, gw, gd = f.length / 2, f.width / 2, f.goal_width / 2, max(0.0, f.goal_depth)
        a = (clamp(q[0], -hl, hl), clamp(q[1], -hw, hw))
        if a == (q[0], q[1]):
            return a
        g = (math.copysign(clamp(abs(q[0]), hl, hl + gd), q[0]), clamp(q[1], -gw, gw))
        return a if math.hypot(a[0] - q[0], a[1] - q[1]) <= math.hypot(g[0] - q[0], g[1] - q[1]) else g

    def _out(self, x: float, y: float, p: dict, h=None) -> float:
        """How far (x, y) is outside the keep-in area (0 = a robot centre may stand there; heading h: _margin)."""
        a = self._area((x, y))
        o = math.hypot(x - a[0], y - a[1])
        for w in self._walls(p):
            o += max(0.0, self._margin(w, h, p) - self._seg(a[0], a[1], w)[0])
        return o

    def _clamp_field(self, q, p: dict, h=None):
        """q moved into the keep-in area (each fence / net margin, posts walked round; heading h: _margin)."""
        x, y = self._area(q)
        for _ in range(4):
            moved = False
            for w in self._walls(p):
                d, nx, ny = self._seg(x, y, w)
                m = self._margin(w, h, p)
                if d < m - 1e-9:
                    x, y, moved = x + (m - d) * nx, y + (m - d) * ny, True
            if not moved:
                break
        return (x, y)

    @staticmethod
    def _brake(b: float, p: dict) -> float:
        """A guard's braking assumption, never more than the shaping can deliver (_smooth's decel_vx, else accel_vx):
        planning a stop at 0.8 m/s^2 that the shaping executes at 0.6 runs the body past the stop line (Dec 2: hidden
        while guard trims fed back into the dribble ramp kept the carry at a crawl)."""
        return min(b, p["decel_vx"] or p["accel_vx"])

    def _fence_guard(self, pose: Pose, want: Cmd, p: dict) -> tuple[Cmd, bool]:
        """Fence guard on the final command, every role: the world velocity toward each fence / net / post is capped
        at what can still brake (wall_brake, after act_lag_s of travel) before its stop line (a fence: the body
        footprint at the current heading, _reach, 0.14 m walking along it, 0.19 m facing it; a net / post:
        robot_radius, or its margin if smaller), and inside the margin a further wall_rep_v * depth share (0 at the
        margin, all at the stop line). It only caps the speed toward the obstacle, never adds a reverse (Dec 1
        floor replay: the old push-away turned the carry's forward command backward, 27 of 53 vx reversals a minute);
        forward / backward never flips sign, sliding along the fence stays; a sideways (vy) share toward it is cut
        before the forward one (a carry lined up along the fence keeps its pace)."""
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        vx, vy = c * want.vx - s * want.vy, s * want.vx + c * want.vy
        hit = False
        ox, oy = c * self.out.vx - s * self.out.vy, s * self.out.vx + c * self.out.vy  # what we are doing now
        for w in self._walls(p):
            d, nx, ny = self._seg(pose.x, pose.y, w)
            m = w[6]
            if d > m + 1.0:
                continue
            stop = self._reach((c, s), nx, ny, p) if w[7] else min(self.f.robot_radius, m)
            vin = -(vx * nx + vy * ny)  # commanded speed toward the wall
            d_eff = d - max(0.0, -(ox * nx + oy * ny)) * p["act_lag_s"]
            cap = math.sqrt(2 * self._brake(p["wall_brake"], p) * max(0.0, d_eff - stop))
            if d < m:
                hit = True
                cap = max(0.0, cap - p["wall_rep_v"] * clamp((m - d) / max(1e-3, m - stop), 0.0, 1.0))
            if vin > cap:
                hit = True
                e, q = vin - cap, s * nx - c * ny   # q: speed toward the wall per m/s of body vy
                lat = -s * vx + c * vy              # body vy now
                if q * lat > 0.0:   # sideways into it goes first (forward is the useful part)
                    dl = -min(e, q * lat) / q
                    vx, vy, e = vx - s * dl, vy + c * dl, e + q * dl
                vx, vy = vx + e * nx, vy + e * ny
        if not hit:
            return want, False
        bx, by = c * vx + s * vy, -s * vx + c * vy
        bx = clamp(bx, min(0.0, want.vx), max(0.0, want.vx))
        return Cmd(clamp(bx, -0.3, max(p["max_vx"], 0.3)), clamp(by, -p["max_vy"], p["max_vy"]), want.wz, want.tag), True

    def _wall_near(self, B, p: dict) -> list:
        """The fences a ball is within wall_ball_m of: "y" a side fence, "x" an end fence beside a mouth."""
        wb, f = p["wall_ball_m"], self.f
        near = []
        if f.width / 2 - abs(B[1]) < wb:
            near.append("y")
        if f.length / 2 - abs(B[0]) < wb and abs(B[1]) >= f.goal_width / 2:
            near.append("x")
        return near

    def _wall_aim(self, B, aim, p: dict):
        """Push direction for a ball within wall_ball_m of a fence (None = not a wall ball): the robot cannot get
        behind it. Side fence: along it toward the attack goal, wall_along_deg inward (the walker pushes at 0.1-0.4
        m/s, too slow for a bank to come off the fence). Two fences (not yet a corner ball): never into the corner; at the attacked end toward the goal, at
        our own end along the side fence.
        Our own end fence beside the mouth: along it away from the mouth (device-free: blue, ball (-1.536, 0.9) was
        pushed (-0.42, -0.91), toward its own mouth). _feasible_dir then steepens it as needed (a ball touching the
        fence is pushed ~20 deg into it: it slides)."""
        near = self._wall_near(B, p)
        if not near:
            return None
        if len(near) == 2:   # near two fences, not in the corner (_corner_ball): never into the corner
            if B[0] * self.att_x > 0:
                if p["end_along"] <= 0:
                    return None  # the attacked end: toward the goal, along the end fence into the mouth
                near = ["x"]     # ... end_along on: along the end fence toward the mouth (below)
            else:
                near = ["y"]     # our own end: along the side fence toward the attack end
        if near[0] == "y":
            a = math.radians(p["wall_along_deg"])
            return math.copysign(math.cos(a), aim[0] - B[0]), -math.copysign(math.sin(a), B[1])
        if B[0] * self.own_x > 0:   # our own end fence: along it away from our mouth, toward the side fence and the
            a = math.radians(p["wall_along_deg"])   # field (never toward our goal line)
            return math.copysign(math.sin(a), self.att_x), math.copysign(math.cos(a), B[1])
        if p["end_along"] > 0:   # the attacked end fence beside the mouth: along it toward the mouth. Parallel: no
            return 0.0, -math.copysign(1.0, B[1])   # angle off the fence survives _feasible_dir (away from that goal line)
        return None  # the attacked end fence: the goal is in that fence, aim straight (it slides along into the mouth)

    def _corner_ball(self, B, p: dict) -> bool:
        """A ball in a corner (its surface within corner_gap_m of a side fence and an end fence beside a mouth): not
        pressed (_corner_hold), latched until it has moved corner_release_m from where it was caught."""
        if self.corner is not None and math.hypot(B[0] - self.corner[0], B[1] - self.corner[1]) < p["corner_release_m"]:
            return True
        self.corner = None
        f = self.f
        x, y = self._ball_in(B)
        g = p["corner_gap_m"] + f.ball_radius
        if f.width / 2 - abs(y) < g and abs(y) >= f.goal_width / 2 and f.length / 2 - abs(x) < g:
            self.corner = (B[0], B[1])
        return self.corner is not None

    def _corner_hold(self, pose: Pose, B, others, p: dict):
        """A ball in a corner: pressing it pins it (Dec 2 floor, run 20261202T081924Z t 57-61 s: red carried into a
        corner ball 4 s with the fence guard on). Stand corner_off_m off it toward the field centre, facing it, until
        it comes out (a referee frees it)."""
        self.pushing = False
        S = self._clamp_field((B[0] - unit(B[0], B[1])[0] * p["corner_off_m"],
                               B[1] - unit(B[0], B[1])[1] * p["corner_off_m"]), p)
        dbg = {"phase": "corner_hold", "target": [round(S[0], 3), round(S[1], 3)]}
        if math.hypot(S[0] - pose.x, S[1] - pose.y) > 0.08:
            return self._goto(pose, S, p, min(p["max_vx"], p["gait_lo"]), others, slow_r=0.2, allow_back=True,
                              tag="corner_hold", back_blend=p["return_back_vx"]), dbg
        err = wrap(math.atan2(B[1] - pose.y, B[0] - pose.x) - pose.yaw)
        return Cmd(0.0, 0.0, self._head_db(err, p["k_turn"] * err, p), "corner_hold"), dbg

    # ------------------------------------------------------------------ other robots
    def _opp_guard(self, pose: Pose, want: Cmd, others, p: dict, vel=None, ball=None) -> Cmd:
        """Any other robot (Coach task or not): the closing speed is capped at what brakes at opp_brake (after
        act_lag_s) before opp_stop_m centre distance, and our share is that cap minus the other robot's own speed at
        us (vel, from _movers): no body rams; a ball between the two (0.54 m) still gets played. The ball player
        (Coach task attack, or role attack without a task) stops 0.09 aggression m closer, but no role
        closes in below 2 robot_radius + opp_gap_m and nobody creeps on at the stop line (owner, Dec 1: keeper and
        attacker tangled at ~1 inch).
        opp_push_v on (Dec 2 floor, run 20261202T083907Z t 36-96 s: a dead ball pressed between attacker and keeper
        at exactly 0.42 m centres, both held at 0 for 60 s): with `ball` between the two (its centre projects inside
        the centre segment, within ball_radius + robot_radius / 2 of it) the floor is 2 robot_radius + opp_ball_gap_m
        (the ball keeps the bodies apart) and the closing speed is capped at opp_push_v: both lean on the ball."""
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        vx, vy = c * want.vx - s * want.vy, s * want.vx + c * want.vy
        ox, oy = c * self.out.vx - s * self.out.vy, s * self.out.vx + c * self.out.vy
        hit, stop = False, p["opp_stop_m"]
        task = p.get("coach_task")
        if task == "attack" or (not task and self.role == "attack"):  # the ball player: a bit closer
            stop -= 0.09 * clamp(p["aggression"], 0.0, 1.0)
        rr = self.f.robot_radius
        stop = max(stop, 2 * rr + p["opp_gap_m"])  # every role: bodies opp_gap_m apart at least
        for i, o in enumerate(others):
            d = math.hypot(pose.x - o.x, pose.y - o.y)
            nx, ny = unit(pose.x - o.x, pose.y - o.y)  # away from the other robot
            vin = -(vx * nx + vy * ny)
            va = max(0.0, vel[i][0] * nx + vel[i][1] * ny) if vel else 0.0  # the other robot coming at us
            lag = (max(0.0, -(ox * nx + oy * ny)) + va) * p["act_lag_s"]
            cap = max(0.0, math.sqrt(2 * self._brake(p["opp_brake"], p) * max(0.0, d - lag - stop)) - va)
            if p["opp_push_v"] > 0 and ball is not None and d > 1e-6:
                bx_, by_ = ball[0] - pose.x, ball[1] - pose.y
                along = -(bx_ * nx + by_ * ny)       # toward the other robot
                if 0.0 < along < d and abs(bx_ * ny - by_ * nx) < self.f.ball_radius + 0.5 * rr:
                    # the normal braking law down to the normal floor, then at most opp_push_v down to the ball floor
                    # (Dec 2 run 20261202T090914Z: a flat opp_push_v cap at any distance held every carry toward
                    # the other robot, 0.8 m away, at 0.15 m/s: red 95 % of its carry frames)
                    cap_b = max(0.0, math.sqrt(2 * self._brake(p["opp_brake"], p) * max(0.0, d - lag - 2 * rr - p["opp_ball_gap_m"])) - va)
                    cap = min(cap_b, max(cap, p["opp_push_v"]))
            if vin > cap:
                hit, vx, vy = True, vx + (vin - cap) * nx, vy + (vin - cap) * ny
        if not hit:
            return want
        bx = clamp(c * vx + s * vy, min(0.0, want.vx), max(0.0, want.vx))  # only slows: vx never flips sign
        return Cmd(bx, clamp(-s * vx + c * vy, -p["max_vy"], p["max_vy"]), want.wz, want.tag)

    def _movers(self, world: World, t: float, p: dict):
        """The other robots now: ([Pose], [(vx, vy)]), each last fix rolled forward (<= 0.5 s) by its low-passed
        velocity (time constant 0.2 s), so the guard sees closing speed, not only our own. A robot seen within
        opp_keep_s counts: a lost robot stops itself within blind_max_m, so its last fix stays a fair obstacle
        (sim 1v1 at max_vx 1.4: bumps over 0.5 m/s 20 -> 12 per 72 matches). Its velocity counts only while the fix
        is fresh (< 0.5 s, the roll-forward cap): after that it is a standing obstacle where the roll ended (a lost
        robot's last velocity held for opp_keep_s was a phantom closing speed that froze us ~0.9 m away)."""
        poses, vels = [], []
        for k, o in world.robots.items():
            if k == self.cfg.id or t - o.t >= p["opp_keep_s"]:
                continue
            last = self.ot.get(k)
            if last is None or o.t > last[0] + 1e-6:
                vx = vy = 0.0
                if last is not None and o.t - last[0] < 0.5:
                    h = o.t - last[0]
                    a = min(1.0, h / 0.2)
                    vx = last[3] + a * ((o.pose.x - last[1]) / h - last[3])
                    vy = last[4] + a * ((o.pose.y - last[2]) / h - last[4])
                last = self.ot[k] = (o.t, o.pose.x, o.pose.y, vx, vy)
            h = min(0.5, t - o.t)
            poses.append(Pose(o.pose.x + last[3] * h, o.pose.y + last[4] * h, o.pose.yaw))
            vels.append((last[3], last[4]) if t - o.t < 0.5 else (0.0, 0.0))
        return poses, vels

    def _shadow(self, B, p: dict):
        """Coach shadow point J: jockey_m goal-side of the ball on the line ball -> own goal centre, never behind
        the guard line (clamped to it = the keeper). Returns (J, on_line)."""
        s = 1.0 if self.own_x > 0 else -1.0
        x_line = self.own_x - s * p["goalie_dist"]
        jm = p["jockey_m"]
        ux, uy = unit(self.own_x - B[0], -B[1])
        J = (B[0] + ux * jm, B[1] + uy * jm)
        if s * J[0] >= s * x_line:
            return (x_line, J[1]), True
        return self._clamp_field(J, p), False

    def _repel(self, pose: Pose, others, p: dict):
        """Steering push away from the other robots within avoid_radius, as a vector added to the unit direction to
        the target: 0 at avoid_radius, avoid_gain at two robot radii (at most twice that), turned 0.5 rad clockwise."""
        rx = ry = 0.0
        r0, rmin = p["avoid_radius"], 2 * self.f.robot_radius
        for o in others:
            dx, dy = pose.x - o.x, pose.y - o.y
            d = math.hypot(dx, dy)
            if d >= r0 or d < 1e-6:
                continue
            k = p["avoid_gain"] * min(2.0, (r0 - d) / max(1e-3, r0 - rmin))
            ux, uy = dx / d, dy / d
            # rotate the push-away 30 deg clockwise: both robots veer to their right, so no head-on stall
            c, s = math.cos(-0.5), math.sin(-0.5)
            rx += k * (c * ux - s * uy)
            ry += k * (s * ux + c * uy)
        return rx, ry

    # ------------------------------------------------------------------ motion primitives
    def _goto(self, pose: Pose, tgt, p: dict, vmax: float, others=(), avoid: float = 1.0,
              slow_r: float = 0.0, allow_back: bool = False, lateral: bool = True, tag: str = "",
              back_blend: float = 0.0) -> Cmd:
        """Walk to the field point tgt: turn toward it (k_turn x heading error, through the heading deadband) with
        vx = vmax cos^2(error), so nothing forward beyond 90 deg off; inside slow_r the speed falls linearly to 0.
        others: robots steered round (_repel x avoid). allow_back: within 0.4 m and more than 2 rad off, back up to
        it instead of turning. back_blend: a target 90 deg or more off is backed toward at up to this speed while
        turning round. lateral: within 0.25 m, vy closes the sideways error (k_vy)."""
        dx, dy = tgt[0] - pose.x, tgt[1] - pose.y
        d = math.hypot(dx, dy)
        ux, uy = (dx / d, dy / d) if d > 1e-6 else (math.cos(pose.yaw), math.sin(pose.yaw))
        rx, ry = self._repel(pose, others, p)
        hx, hy = ux + avoid * rx, uy + avoid * ry
        err = wrap(math.atan2(hy, hx) - pose.yaw)
        speed = vmax * (min(1.0, d / slow_r) if slow_r > 0 else 1.0)
        self.slow |= d < slow_r   # arriving: a real slow-down
        sign = 1.0
        if allow_back and abs(err) > 2.0 and d < 0.4:
            err, sign = wrap(err + math.pi), -1.0
        c = max(0.0, math.cos(err))
        vx = sign * speed * c * c
        if back_blend > 0 and sign > 0 and c == 0.0:  # target behind: back toward it while turning round
            vx = -min(speed, back_blend) * math.cos(err) ** 2
        vy = 0.0
        if lateral and d < 0.25:
            vy = p["k_vy"] * to_body(pose, dx, dy)[1]
        return Cmd(vx, vy, self._head_db(err, p["k_turn"] * err, p), tag)

    def _head_db(self, err: float, wz: float, p: dict, db_deg: float | None = None) -> float:
        """Heading deadband with hysteresis, matched to the robot's heading hold (it replaces a walking |wz| < 0.1
        with its own IMU hold): below goto_db_deg of heading error we send wz exactly 0 so the IMU hold steers;
        we take the turn back only above twice that, and then never with less than wz_floor (no (0, 0.1) dither).
        Floor Dec 1: goto sat 28-43 % of frames inside the 0.1 band, crossing it 1.5-4.6 times a second. A big error
        (a real turn) always turns; stops are untouched. goto_db_deg 0 = off. db_deg: this band instead of the
        setting (the jockey's)."""
        db = math.radians(p["goto_db_deg"] if db_deg is None else db_deg)
        if db <= 0:
            return wz
        # a law whose own wz is 0 has finished its turn: the latch goes with it. Only the dribble's line mode gets
        # here with an error above the band (its own dribble_db_deg deadband, 7 deg, sits above goto_db_deg 6): the
        # latch held on from 7 down to 6 deg sent the wz floor every time tag noise crossed 7 (wz 0.15, 0, 0.15, ...)
        self.head_on = wz != 0.0 and abs(err) > (db if self.head_on else 2 * db)
        if not self.head_on:
            return 0.0
        return math.copysign(max(abs(wz), p["wz_floor"]), wz)

    def _open_side(self, others, p: dict) -> None:
        """aim_open_m on: self.aim_side = the side of the attacked mouth away from its keeper (+-1), 0 = no keeper.
        The keeper: the other robot nearest the attack goal line, within aim_gk_m of it (aim_gk_m + 0.2 once found)
        and in front of the mouth (|y| < half the mouth + robot_radius). The side is kept until the keeper stands
        aim_switch_m over onto it, so its shuffle and tag noise never flip the aim."""
        f = self.f
        gk = min(others, key=lambda o: abs(self.att_x - o.x), default=None)
        if (p["aim_open_m"] <= 0 or gk is None or abs(gk.y) > f.goal_width / 2 + f.robot_radius
                or abs(self.att_x - gk.x) > p["aim_gk_m"] + (0.2 if self.aim_side else 0.0)):
            self.aim_side = 0.0
        elif not self.aim_side or gk.y * self.aim_side > p["aim_switch_m"]:
            self.aim_side = -1.0 if gk.y >= 0 else 1.0

    def _aim(self, B, p: dict, x: float):
        """Aim point in the attacked mouth for ball B: past its keeper (aim_side, aim_open_m on) on the goal line
        aim_open_m inside the far post (never closer than a ball radius); else at x the Coach's coach_aim_y, or the
        ball's y times aim_y_frac. aim_cone_deg on: at most that angle off straight-in from the mouth's nearest point."""
        f = self.f
        hw = f.goal_width / 2 - f.ball_radius
        if self.aim_side:
            x, y = self.att_x, self.aim_side * min(hw, f.goal_width / 2 - p["aim_open_m"])
        else:
            ay = p.get("coach_aim_y")  # coach: the side of the mouth away from the opponent
            y = clamp(B[1] * p["aim_y_frac"] if ay is None else ay, -hw, hw)
        if p["aim_cone_deg"] > 0:   # close to the mouth: straight in beats across it (aim_cone_deg)
            lim = abs(x - B[0]) * math.tan(math.radians(p["aim_cone_deg"]))
            yb = clamp(B[1], -hw, hw)
            y = clamp(y, yb - lim, yb + lim)
        return x, y

    def _frame(self, pose: Pose, B, p: dict, u0=None):
        """Push frame at ball B: u (toward the attack goal, or u0 as given), n, a, l, phi (module doc)."""
        aim = self._aim(B, p, self.att_x)
        ux, uy = u0 or self._feasible_dir(B, self._wall_aim(B, aim, p) or unit(aim[0] - B[0], aim[1] - B[1]), p)
        nx, ny = -uy, ux
        rx, ry = pose.x - B[0], pose.y - B[1]
        a, l = rx * ux + ry * uy, rx * nx + ry * ny
        return (ux, uy), (nx, ny), a, l, math.atan2(l, a)

    def _feasible_dir(self, B, u0, p: dict):
        """Smallest rotation of the push direction whose stage point behind the ball is reachable: a robot standing
        there heading along the push clears every fence by its footprint (_reach; the ball itself >= ball_radius off
        the fence, _ball_in). A ball touching a side fence is pushed ~20 deg into it and slides along it, instead
        of an unreachable shot line (the 0.18 m circle forced 40-45 deg: pinned, run 20261202T105229Z). Never a
        push toward our own goal line, except along our own end fence away from the mouth (its ray meets our goal
        line outside the mouth, moving away from the centre line); for a ball near a fence (wall_ball_m) never one
        more than wall_steep_deg into it (pinned; this replaces the _wall_room back-off), near two
        never one toward both (into the corner). None reachable (a ball in a pocket by a corner): the allowed one
        nearest the aim (the robot gets as close as the fence lets it)."""
        f = self.f
        B = self._ball_in(B)
        d = f.ball_radius + f.robot_radius + 0.03
        first = None
        att, ox = math.copysign(1.0, self.att_x), self.own_x
        near = self._wall_near(B, p)
        two = len(near) == 2   # near two fences: never into the corner (toward both)
        own_end = "x" in near and B[0] * ox > 0
        steep = math.sin(math.radians(p["wall_steep_deg"]))
        hw = f.goal_width / 2
        for k in range(0, 73):
            rot = math.radians(5 * ((k + 1) // 2) * (1 if k % 2 else -1))
            c, s = math.cos(rot), math.sin(rot)
            u = (c * u0[0] - s * u0[1], s * u0[0] + c * u0[1])
            if u[0] * att < -1e-9 and (not own_end or u[1] * B[1] <= 0.0 or abs(B[1] + u[1] / u[0] * (ox - B[0]))
                                       < f.goal_width / 2 + f.ball_radius + 0.1):
                continue   # toward our own goal line: only along our end fence, away from the mouth
            if two and u[0] * B[0] > 1e-9 and u[1] * B[1] > 1e-9:
                continue
            if "y" in near and u[1] * math.copysign(1.0, B[1]) > steep:
                continue   # steeply into the side fence it is on: pinned, it never moves
            if "x" in near and u[0] * math.copysign(1.0, B[0]) > steep and (
                    B[0] * self.att_x < 0 or abs(B[1] + u[1] / u[0] * (math.copysign(f.length / 2, B[0]) - B[0])) >= hw):
                continue   # ... or the end fence (at the attacked end unless its ray enters the mouth: a shot)
            sx, sy = B[0] - u[0] * d, B[1] - u[1] * d
            if self._out(sx, sy, p, u) <= 0.0:
                return u
            if first is None:
                first = u
        return first or u0

    def _route(self, pose: Pose, B, u, n, phi: float, clear: float, p: dict, t: float):
        """Next waypoint around the ball toward the stage behind it. The way round is kept for
        orbit_hold_s; a waypoint slightly outside the field margin is clamped in, not rejected
        (rejecting it used to flip the side every tick next to a wall)."""
        rr = clear * 1.15
        S = self._clamp_field((B[0] - u[0] * rr, B[1] - u[1] * rr), p)
        R = (pose.x, pose.y)
        if math.hypot(R[0] - B[0], R[1] - B[1]) > clear and seg_dist(R, S, B) >= clear:
            return S
        step = math.radians(70)

        def wp(s):
            pw = phi + s * step
            pw = clamp(pw, -math.pi, math.pi) if s * phi >= 0 else pw
            return (B[0] + rr * (math.cos(pw) * u[0] + math.sin(pw) * n[0]),
                    B[1] + rr * (math.cos(pw) * u[1] + math.sin(pw) * n[1]))

        def inside(W, slack):
            return self._out(W[0], W[1], p) <= slack

        if not self.orbit_side or t >= self.side_until:
            if abs(phi) > 0.35:
                pref = math.copysign(1.0, phi)
            else:
                pref = self.orbit_side or (-1.0 if B[1] * n[1] + B[0] * n[0] > 0 else 1.0)
            side = pref if inside(wp(pref), p["orbit_slack"]) or not inside(wp(-pref), 0.0) else -pref
            if side != self.orbit_side:
                self.side_until = t + p["orbit_hold_s"]
            self.orbit_side = side
        return self._clamp_field(wp(self.orbit_side), p)

    # ------------------------------------------------------------------ push (a defender clearing the ball)
    def _clear_push(self, pose: Pose, B, others, p: dict, t: float, u0=None):
        """Walk round to the stage behind the ball (k_curve*|l| back), then on the shot line walk push_ahead
        through it; on the line next to the ball but facing > push_max_heading_deg off: square up first. The shot
        line points at the attack goal, or along u0 when given (the keeper sweep)."""
        f = self.f
        c = f.ball_radius + f.robot_radius
        u, n, a, l, phi = self._frame(pose, B, p, u0)
        clear = c + p["clear_margin"]
        cone = math.radians(p["behind_cone_deg"])
        self.behind = abs(phi) > (cone - math.radians(15) if self.behind else cone)
        if not self.behind:
            self.pushing = False
            tgt = self._route(pose, B, u, n, phi, clear, p, t)
            return self._goto(pose, tgt, p, p["max_vx"], others, tag="route"), \
                {"phase": "route", "target": [round(tgt[0], 3), round(tgt[1], 3)], "lat": round(l, 3)}
        herr = wrap(math.atan2(u[1], u[0]) - pose.yaw)
        tol = p["push_lat_tol"]
        on_line = abs(l) < (2 * tol if self.pushing else tol)
        dB = math.hypot(pose.x - B[0], pose.y - B[1])
        close = dB < c + 0.15
        lim = p["push_max_heading_deg"]
        if on_line and close and abs(herr) > math.radians(lim + (15 if self.pushing else 0)):
            # pushes that began 50-130 deg off the shot line knocked the ball sideways: square up first,
            # stepping back while the body is within clear_margin of the ball so turning can't clip it
            self.pushing = False
            bx, _ = to_body(pose, B[0] - pose.x, B[1] - pose.y)
            vx = -p["square_back_vx"] if dB < clear and bx > 0 else 0.0
            return Cmd(vx, clamp(-p["k_vy"] * l, -p["max_vy"], p["max_vy"]), p["k_turn"] * herr, "square"), \
                {"phase": "square", "target": [round(B[0], 3), round(B[1], 3)], "lat": round(l, 3)}
        self.pushing = on_line
        # far off the line -> stage behind the ball (k_curve*|l|); on the line -> aim push_ahead beyond the ball
        w = min(1.0, abs(l) / (2 * tol))
        back = p["k_curve"] * abs(l) * w - p["push_ahead"] * (1.0 - w)
        tgt = (B[0] - u[0] * back, B[1] - u[1] * back)
        if back > 0:
            tgt = self._clamp_field(tgt, p)
        phase = "push" if self.pushing and close else "approach"
        cmd = self._goto(pose, tgt, p, p["max_vx"], others, avoid=0.3 if phase == "push" else 1.0, lateral=False, tag=phase)
        if self.pushing:  # slide onto the shot line with the weak lateral axis
            cmd = Cmd(cmd.vx, clamp(-p["k_vy"] * l, -p["max_vy"], p["max_vy"]) * (1 - w),
                      cmd.wz * p["push_turn_scale"], phase)
        return cmd, {"phase": phase, "target": [round(tgt[0], 3), round(tgt[1], 3)], "lat": round(l, 3),
                     "push": [round(u[0], 3), round(u[1], 3)]}

    # ------------------------------------------------------------------ attack = dribble
    def _dr_eta(self, pose: Pose, Q, u, p: dict) -> float:
        """Seconds until we stand at the contact point behind Q (push direction u): start-up (less if already
        moving that way) + distance at the measured gait speed (+ the walk round the ball) + half the turn."""
        c = self.f.ball_radius + self.f.robot_radius
        S = (Q[0] - u[0] * c, Q[1] - u[1] * c)
        d = math.hypot(S[0] - pose.x, S[1] - pose.y)
        a = (pose.x - Q[0]) * u[0] + (pose.y - Q[1]) * u[1]
        d += 1.5 * max(0.0, a + 0.5 * c)  # in front of the ball: walk round it
        v = max(0.1, p["dribble_gait_gain"] * p["max_vx"])
        head = math.atan2(S[1] - pose.y, S[0] - pose.x) if d > 0.15 else math.atan2(u[1], u[0])
        turn = abs(wrap(head - pose.yaw))
        v0 = max(0.0, self.out.vx) * max(0.0, math.cos(turn))
        return p["dribble_onset_s"] * (1.0 - min(1.0, v0 / v)) + d / v + 0.5 * turn / max(0.1, p["max_wz"])

    def _dr_dir(self, P, p: dict):
        """Unit push direction for a ball at P: toward the aim point (_aim; x at the back of the attacked goal unless
        aiming past a keeper), a fence ball along its fence (_wall_aim), turned until its stage is reachable
        (_feasible_dir)."""
        aim = self._aim(P, p, self.att_x * (1 + self.f.goal_depth / max(1e-3, abs(self.att_x))))
        return self._feasible_dir(P, self._wall_aim(P, aim, p) or unit(aim[0] - P[0], aim[1] - P[1]), p)

    def _attack_dribble(self, pose: Pose, B, bv, others, p: dict, t: float, dt: float):
        """Meet the ball where it will be, then keep touching it toward the goal (see the module doc):
        - meeting point: fixed point of "ball after our ETA" (dribble_horizon_s cap); at the ball (dribble_near_m)
          the ball itself. A velocity change > dribble_cone_deg or 0.3 m/s is a deflection: filters snap.
        - steering: pure pursuit, lookahead dribble_look_m + dribble_look_s * speed, wz = v * kappa with v cut to
          sqrt(dribble_alat / |kappa|). In front of the ball: orbit round it (_route).
        - line mode (behind the ball within dribble_line_m, |lateral| < dribble_line_lat, heading within
          dribble_line_deg): heading on the push direction with a dribble_db_deg deadband, lateral error by vy.
        - speed: closing speed dribble_close at the touch (hit hard and straight), dribble_margin one step out,
          braking-limited beyond; jerk-limited; off centre at the ball it keeps pace without closing in.
"""
        f = self.f
        B = self._ball_in(B)
        c = f.ball_radius + f.robot_radius
        clear = c + p["clear_margin"]
        fresh = t - self.dr_t > 0.5
        self.dr_t = t
        if fresh:
            self.shot = 0
        # ball velocity: light low-pass; a big change of direction/speed is a deflection -> snap and re-solve
        sp = math.hypot(bv[0], bv[1])
        deflect = False
        if fresh or self.dr_bv is None:
            self.dr_bv = bv
        else:
            fv = self.dr_bv
            fs = math.hypot(fv[0], fv[1])
            ang = abs(wrap(math.atan2(bv[1], bv[0]) - math.atan2(fv[1], fv[0]))) if min(sp, fs) > 0.15 else 0.0
            if ang > math.radians(p["dribble_cone_deg"]) or abs(sp - fs) > 0.3:
                deflect = True
                self.deflects += 1
                self.dr_bv = bv
            else:
                k = min(1.0, dt / 0.1)
                self.dr_bv = (fv[0] + k * (bv[0] - fv[0]), fv[1] + k * (bv[1] - fv[1]))
        bvf = self.dr_bv
        # meeting point: fixed point of "ball after our ETA", capped at the horizon
        P, u = B, self._dr_dir(B, p)
        if math.hypot(bvf[0], bvf[1]) > 0.05:
            for _ in range(4):
                P = self._ball_at(B, bvf, min(p["dribble_horizon_s"], self._dr_eta(pose, P, u, p)), p)
                u = self._dr_dir(P, p)
            # at the ball: play the ball itself (a far meeting point swings the line under a carried ball)
            w = clamp((math.hypot(pose.x - B[0], pose.y - B[1]) - c) / p["dribble_near_m"], 0.0, 1.0)
            P = (B[0] + w * (P[0] - B[0]), B[1] + w * (P[1] - B[1]))
        if fresh or deflect or self.dr_P is None or math.hypot(P[0] - self.dr_P[0], P[1] - self.dr_P[1]) > 0.25:
            self.dr_P = P
        else:  # 3 s of prediction multiplies velocity noise: smooth the point (tau 0.2 s)
            k = min(1.0, dt / 0.2)
            self.dr_P = (self.dr_P[0] + k * (P[0] - self.dr_P[0]), self.dr_P[1] + k * (P[1] - self.dr_P[1]))
        P = self.dr_P
        u = self._dr_dir(P, p)
        n = (-u[1], u[0])
        rx, ry = pose.x - P[0], pose.y - P[1]
        a, l = rx * u[0] + ry * u[1], rx * n[0] + ry * n[1]
        phi = math.atan2(l, a)
        cone = math.radians(p["behind_cone_deg"])
        self.behind = abs(phi) > (cone - math.radians(15) if self.behind else cone)
        d_side = self._dr_side(P, u, n, p)
        le = l - d_side  # lateral error from our (offset) line
        # The speed ramp runs from the dribble's own last plan, not the sent command: a guard's trim (fence, robot)
        # is a filter on the output; fed back as the ramp's start it compounded every tick and the carry settled at
        # a few cm/s against a 0.55 plan (Dec 2 run 20261202T105229Z, ~80 s at a fence ball twice). _smooth still
        # limits the real acceleration from what was sent. A fresh dribble starts from the sent speed.
        v_out = max(0.0, self.out.vx)
        if fresh:
            self.dr_v = v_out
        v_now = self.dr_v
        L = p["dribble_look_m"] + p["dribble_look_s"] * v_out
        gap = math.hypot(pose.x - B[0], pose.y - B[1]) - c

        def route_carrot():
            tgt = self._route(pose, P, u, n, phi, clear, p, t)
            ex, ey = unit(tgt[0] - pose.x, tgt[1] - pose.y)
            back = c + 1.2 * abs(le)  # a far-off-line robot stages further back: it joins the line at a shallow angle
            Sf = self._clamp_field((P[0] - u[0] * back + n[0] * d_side, P[1] - u[1] * back + n[1] * d_side), p, u)
            if seg_dist((pose.x, pose.y), Sf, P) >= clear:
                tgt, (ex, ey) = Sf, u  # ... and the carrot runs on along the line, not past the stage
            d = math.hypot(tgt[0] - pose.x, tgt[1] - pose.y)
            if d < L:  # never chase a point inside the turning circle: extend it
                return (tgt[0] + ex * (L - d), tgt[1] + ey * (L - d))
            return tgt

        if not self.behind:
            carrot, phase = route_carrot(), "dr_route"
        else:
            # pure pursuit on the ball line; far off the line the carrot stays behind the ball so the robot joins
            # the line before it reaches the ball; the carrot is always >= L/2 ahead of us
            along = max(a + 0.5 * L, min(a + L, -(c + 1.2 * max(0.0, abs(le) - 0.03))))
            carrot = (P[0] + u[0] * along + n[0] * d_side, P[1] + u[1] * along + n[1] * d_side)
            phase = "dr_carry" if gap < 0.15 and abs(le) < 0.08 else "dr_chase"
            bd = p["carrot_blend_deg"]
            wb = clamp((abs(phi) - cone) / math.radians(bd), 0.0, 1.0) if bd > 0 else 1.0
            if wb < 1.0:  # just past the route <-> chase boundary: the route's carrot, handed over by phi (no jump)
                rc = route_carrot()
                carrot = (rc[0] + wb * (carrot[0] - rc[0]), rc[1] + wb * (carrot[1] - rc[1]))
        carrot = self._clamp_field(carrot, p, ALONG)   # a carrot along the fence: the body walking along it
        rpx, rpy = self._repel(pose, others, p)
        bx, by = to_body(pose, carrot[0] - pose.x + L * rpx, carrot[1] - pose.y + L * rpy)
        Ld = max(0.05, math.hypot(bx, by))
        alpha = math.atan2(by, bx)
        kap = 2.0 * math.sin(alpha) / Ld
        alat = min(p["dribble_alat"], p["max_alat"]) if p["max_alat"] > 0 else p["dribble_alat"]  # plan within shape's cap
        vmax = p["max_vx"]
        v_des = min(vmax, math.sqrt(alat / max(1e-6, abs(kap))))
        # closing speed toward the ball: braking-limited far out, dribble_margin one step out, dribble_close at touch
        dxb, dyb = B[0] - pose.x, B[1] - pose.y
        bear = math.cos(wrap(math.atan2(dyb, dxb) - pose.yaw))
        if bear > 0.5:
            vb = bvf[0] * math.cos(pose.yaw) + bvf[1] * math.sin(pose.yaw)
            g = max(0.0, gap)
            rel = p["dribble_close"] + (p["dribble_margin"] - p["dribble_close"]) * min(1.0, g / 0.15)
            rel += math.sqrt(2 * 0.5 * max(0.1, p["decel_vx"] or p["accel_vx"]) * max(0.0, g - 0.15))
            if gap < 0.25 and abs(le) > 0.06:  # off-centre at the ball: keep pace, but don't close in until lined up
                rel = min(rel, max(0.15, rel * clamp(1.0 - (abs(le) - 0.06) / 0.08, 0.0, 1.0)))  # (never a stall)
            v_des = min(v_des, max(0.0, vb) + rel)
        # line mode: close behind the ball and roughly lined up -> the heading tracks the push direction (plus a
        # gentle pull toward the line), a deadband ignores small errors and vy slides off the lateral error
        herr = wrap(math.atan2(u[1], u[0]) - pose.yaw)
        if self.behind and a < 0:
            k_in = 0.0 if not self.dr_line else 1.0
            self.dr_line = (gap < p["dribble_line_m"] + 0.2 * k_in and abs(le) < p["dribble_line_lat"] * (1 + 0.5 * k_in)
                            and abs(herr) < math.radians(p["dribble_line_deg"]) * (1 + 0.4 * k_in))
        else:
            self.dr_line = False
        if self.dr_line:
            v_des = vmax
            if bear > 0.5:
                vb = bvf[0] * math.cos(pose.yaw) + bvf[1] * math.sin(pose.yaw)
                g = max(0.0, gap)
                close = p["dribble_close"]
                rel = close + (max(close, p["dribble_margin"]) - close) * min(1.0, g / 0.15)
                rel += math.sqrt(2 * 0.5 * max(0.1, p["decel_vx"] or p["accel_vx"]) * max(0.0, g - 0.15))
                if gap < 0.25 and abs(le) > 0.06:  # off-centre at the ball: keep pace, slide
                    wall = min(f.length / 2 - abs(B[0]), f.width / 2 - abs(B[1])) < c + 0.05  # (a wall ball may
                    rel = max(0.15 if wall else 0.0, rel * clamp(1.0 - (abs(le) - 0.06) / 0.08, 0.0, 1.0))  # not let us)
                v_des = min(v_des, max(0.0, vb) + rel)
        v_des = self._shot(pose, B, u, herr, le, gap, others, v_des, t, p)
        sd = p["spin_deg"]
        if sd > 0:  # one continuous speed law: cos^2 of the carrot's bearing, an arc (>= arc_vx) up to spin_deg
            out = min(sd, p["spin_out_deg"]) if self.dr_spin and not fresh else sd
            self.dr_spin = spin = abs(alpha) > math.radians(out) and not self.dr_line
            if not self.dr_line:
                ca = max(0.0, math.cos(alpha))
                v_des = min(v_des, max(p["arc_vx"], vmax * ca * ca))
        else:  # off: the old cliff
            spin = abs(alpha) > math.radians(75) and not self.dr_line
        if spin:
            v_des = 0.0
        self.slow |= spin or gap < 0.25   # turn on the spot / the ball close: real slow-downs (_gait)
        # jerk-limited speed (time constant 0.25 s toward v_des)
        dec = p["decel_vx"] or p["accel_vx"]
        a_t = clamp((v_des - v_now) / 0.25, -dec, p["accel_vx"])
        j = p["dribble_jerk"] * dt
        self.dr_a = clamp(self.dr_a + clamp(a_t - self.dr_a, -j, j), -dec, p["accel_vx"])
        v = clamp(v_now + self.dr_a * dt, 0.0, vmax)
        if (v - v_des) * self.dr_a > 0 and abs(v - v_des) < abs(self.dr_a) * dt:
            v = v_des
        lo, hi = p["gait_lo"], p["gait_hi"]
        if lo < v < hi:  # the walker's gait switch: step across the band, don't stall in it
            v = hi if v_des >= hi else lo if v_des <= lo else v
        self.dr_a = (v - v_now) / max(1e-3, dt)  # back-calculated: no wind-up at a clamp
        self.dr_v = v
        herr_s = alpha  # the heading error this law steers out (for the heading deadband, _head_db)
        if spin:
            wz = clamp(1.5 * alpha, -p["max_wz"], p["max_wz"])
        elif self.dr_line:
            ah = herr_s = wrap(herr - math.atan2(le, p["dribble_line_look"]))
            ah = math.copysign(max(0.0, abs(ah) - math.radians(p["dribble_db_deg"])), ah)
            wz = clamp(p["dribble_k_head"] * ah, -alat / max(v, 0.2), alat / max(v, 0.2))
        else:  # curvature times speed, bounded by the lateral-acceleration limit
            wz = kap * max(v, 0.2)
            wz = clamp(wz, -alat / max(v, 0.2), alat / max(v, 0.2))
        wz = self._turn_commit(self._head_db(herr_s, wz, p), spin, t, p)
        vy = 0.0
        if self.dr_line:  # world lateral correction along -n, expressed in the body frame
            vy = clamp(-p["dribble_k_vy"] * le * (-math.sin(pose.yaw) * n[0] + math.cos(pose.yaw) * n[1]),
                       -p["max_vy"], p["max_vy"])
        elif self.behind and gap < 0.3 and abs(le) < 0.2:  # slide the last centimetres with the lateral axis
            vy = clamp(-p["k_vy"] * le, -p["max_vy"], p["max_vy"])
        self.pushing = phase == "dr_carry"
        dbg = {"phase": phase, "target": [round(carrot[0], 3), round(carrot[1], 3)], "lat": round(le, 3),
               "push": [round(u[0], 3), round(u[1], 3)],
               "intercept": [round(P[0], 3), round(P[1], 3)], "kappa": round(kap, 2), "v_des": round(v_des, 2)}
        if deflect:
            dbg["deflect"] = 1
        if self.shot:
            dbg["shot"] = "strike" if self.shot == 1 else "release"
        return Cmd(v, vy, wz, phase), dbg

    def _shot(self, pose: Pose, B, u, herr: float, le: float, gap: float, others, v_des: float, t: float,
              p: dict) -> float:
        """shot_vx on: the dribble's speed v_des for a shot (self.shot 0 none, 1 strike, 2 release). Strike: in line
        mode, the ball within shot_range_m of the attacked goal line, heading within shot_deg of the push and the
        lateral error within shot_lat (1.5x once striking), the push ray crossing the goal line inside the mouth and
        its path from the ball clear of every other robot's body (robot_radius + ball_radius + shot_clear_m from the
        segment): walk through the ball at shot_vx (absolute), so it leaves with the trot's full speed. Release: once
        the ball runs clearly ahead (surface gap > shot_gap_m + 0.05) or another robot is within the guard's floor +
        shot_rel_m, stop pushing (v_des 0) for shot_hold_s or until the ball is slower than shot_roll_v, then play on.
        A strike never starts with that robot already within the release distance (Dec 2 review: it struck one tick,
        released >= 0.3 s and repeated, so the attacker barely pushed near the keeper).
        The guards stay on the body as always: the shot gives the ball speed before they bite, it never loosens them."""
        if p["shot_vx"] <= 0:
            self.shot = 0
            return v_des
        f = self.f
        rr, br = f.robot_radius, f.ball_radius
        if self.shot == 2:
            bs = math.hypot(*(self.dr_bv or (0.0, 0.0)))
            if t - self.shot_t < p["shot_hold_s"] and (t - self.shot_t < 0.3 or bs > p["shot_roll_v"]):
                return 0.0
            self.shot = 0
        k = 1.5 if self.shot == 1 else 1.0
        ok = (self.dr_line and abs(self.att_x - B[0]) <= p["shot_range_m"] and gap < p["shot_gap_m"]
              and abs(herr) < math.radians(p["shot_deg"]) * k and abs(le) < p["shot_lat"] * k
              and abs(u[0]) > 1e-3 and (self.att_x - B[0]) * u[0] > 0)
        if ok:
            s = (self.att_x - B[0]) / u[0]
            G = (self.att_x, B[1] + s * u[1])
            ok = abs(G[1]) < f.goal_width / 2 - br and all(
                seg_dist(B, G, (o.x, o.y)) > rr + br + p["shot_clear_m"] for o in others)
        floor = max(p["opp_stop_m"] - 0.09 * clamp(p["aggression"], 0.0, 1.0), 2 * rr + p["opp_gap_m"])
        near = any(math.hypot(pose.x - o.x, pose.y - o.y) < floor + p["shot_rel_m"] for o in others)
        if self.shot == 1 and (gap > p["shot_gap_m"] + 0.05 or near):
            self.shot, self.shot_t = 2, t
            return 0.0
        ok = ok and (self.shot == 1 or not near)   # a strike starts only where it would not release at once
        self.shot = 1 if ok else 0
        return min(p["max_vx"], p["shot_vx"]) if ok else v_des

    def _dr_side(self, P, u, n, p: dict) -> float:
        """Signed offset (m, along n) of the line we walk beside the ball line: the ball on our field-centre side
        (y = 0, the line between the goal centres), so the robot is never asked to stand between the ball and the
        near fence and a ball that slides off the leg goes toward the middle. Latched; it changes when the ball is
        0.15 m on the other side of the centre line, or when our side's stage point is outside the keep-in area."""
        bias = p["dribble_side_m"]
        if bias <= 0:
            return 0.0
        k = n[1] * P[1]  # > 0: +n points away from the centre line
        if not self.dr_side or abs(k) > 0.15 * abs(n[1]) and k * self.dr_side < 0:
            self.dr_side = 1.0 if k >= 0 else -1.0
        c = self.f.robot_radius + self.f.ball_radius
        for sg in (self.dr_side, -self.dr_side):
            if self._out(P[0] - u[0] * c + n[0] * sg * bias, P[1] - u[1] * c + n[1] * sg * bias, p) <= 0.0:
                self.dr_side = sg
                break
        return self.dr_side * bias

    def _turn_commit(self, wz: float, spin: bool, t: float, p: dict) -> float:
        """Minimum turn commitment: a turn the other way waits dribble_commit_s unless it is big
        (dribble_commit_wz) or a turn on the spot."""
        sg = 1.0 if wz > 0 else -1.0
        if abs(wz) > 0.2 and self.dr_sg and sg != self.dr_sg and not spin:
            if self.dr_flip_t is None:
                self.dr_flip_t = t
            if t - self.dr_flip_t < p["dribble_commit_s"] and abs(wz) < p["dribble_commit_wz"]:
                return sg * 0.2
            self.dr_sg, self.dr_flip_t = sg, None
        else:
            self.dr_flip_t = None
            if abs(wz) > 0.2:
                self.dr_sg = sg
        return wz

    # ------------------------------------------------------------------ defend
    def _defend(self, pose: Pose, B, bv, others, p: dict, t: float):
        """Keeper on the guard line (goalie_dist in front of the goal line), body sideways (forward/back walking
        slides along it): the middle of the mouth shifted toward the ball as it threatens (_gk_target, _hold).
        Away from the line: walk back (round a slow ball, _detour), or block the ball's path when the line can't be
        reached in time (_block). A slow ball inside the clear zone is cleared (push controller). The Coach task
        defend holds the shadow point J instead, facing the ball (on the guard line: the keeper).
        Vs a human the mouth is wide (guard_line_m): on the line it slides instead of turning to walk."""
        f = self.f
        s = 1.0 if self.own_x > 0 else -1.0
        gl = abs(self.own_x)
        depth = gl - s * B[0]  # ball distance in front of own goal line
        hyst = 0.12 if self.clearing else 0.0
        approach = s * bv[0]
        # under pressure a contested ball is cleared only from goal-side: walking round it opens the goal
        side_ok = not (self.solo and self.b_press and self.b_state == "contested") or \
            gl - s * pose.x < depth - (0.0 if self.clearing else 0.05)
        coach = p.get("coach_task") == "defend"
        gm = p["guard_line_m"] if self.solo else 0.0
        # not cleared: a ball crossing in front (|vy| > clear_lat_v: it is gone before we turn to it) or one on the
        # goal line / against a post (depth < clear_line_m: no room behind it; turning in place to push it along
        # the line left the mouth open 0.9 s on the Nov 29 floor). The guard holds the line instead.
        clear = (not coach and not self.hold_goal and side_ok and depth < p["clear_depth"] + hyst
                 and abs(B[1]) < f.goal_width / 2 + p["clear_width_extra"] + hyst and approach < p["clear_max_speed"]
                 and abs(bv[1]) < p["clear_lat_v"] + (0.1 if self.clearing else 0.0)
                 and depth > p["clear_line_m"] - (0.05 if self.clearing else 0.0))
        if gm > 0 and not self.hold_goal and clear != self.clearing:
            if t - self.clear_sw_t < 0.8:  # wide-mouth goalie: clear <-> guard flips want opposite headings
                clear = self.clearing
            else:
                self.clear_sw_t = t
        if clear:
            self.clearing, self.returning = True, False
            cmd, dbg = self._clear_push(pose, B, others, p, t)
            dbg["phase"] = "clear_" + dbg["phase"]
            return cmd, dbg
        self.clearing = False
        u = self._sweep(pose, B, bv, others, p)
        if u is not None:
            self.returning = False
            cmd, dbg = self._clear_push(pose, B, others, p, t, u)
            dbg["phase"] = "sweep_" + dbg["phase"]
            return self._sweep_guard(pose, B, cmd), dbg
        self.pushing = False
        x_line = self.own_x - s * p["goalie_dist"]
        lim = f.goal_width / 2 + p["goalie_margin"]
        Bg, bvg = self._gk_ball(B, bv, t, p)  # positioning only: the ball as the keeper saw it gk_lag_s ago
        G, shot = self._gk_target(Bg, bvg, x_line, s * bvg[0], t, p, pose)
        jockey = False
        if coach:
            J, on_line = self._shadow(B, p)
            if self.jk is None or t - self.jk[2] > 0.5 or math.hypot(J[0] - self.jk[0], J[1] - self.jk[1]) > 0.5:
                self.jk = (J[0], J[1], t)
            else:  # low-pass ~0.3 s: ball jitter is not mirrored
                k = min(1.0, (t - self.jk[2]) / 0.3)
                self.jk = (self.jk[0] + k * (J[0] - self.jk[0]), self.jk[1] + k * (J[1] - self.jk[1]), t)
            if not on_line:  # jockey: hold J facing the ball
                jockey = True
                G = self._clamp_field((self.jk[0], self.jk[1]), p)
                x_line = G[0]
        dx, dy = G[0] - pose.x, G[1] - pose.y
        dist = math.hypot(dx, dy)
        c, sn = math.cos(pose.yaw), math.sin(pose.yaw)
        ahead = (G[0] - pose.x - (c * self.out.vx - sn * self.out.vy) * p["act_lag_s"],
                 G[1] - pose.y - (sn * self.out.vx + c * self.out.vy) * p["act_lag_s"])  # hold error, act_lag_s on
        self.returning = dist > (0.12 if self.returning else p["goalie_reach"])
        if gm > 0 and abs(pose.x - x_line) < (gm if self.returning else 1.5 * gm) and abs(pose.y) < lim + 0.1:
            self.returning = False  # on the line already: slide along it (guard), don't turn and walk
        tgt = [round(G[0], 3), round(G[1], 3)]
        if self.returning and gm > 0:  # from afar aim at the mouth centre first: a target sliding along a wide mouth
            w = clamp(1.0 - (dist - 0.4) / 0.8, 0.0, 1.0)  # swings the heading (turn reversals)
            G = (G[0], G[1] * w)
            dx, dy = G[0] - pose.x, G[1] - pose.y
            tgt = [round(G[0], 3), round(G[1], 3)]
        vret = min(p["max_vx"], p["return_vx"])
        if self.returning:
            dbg = {"phase": "return", "target": tgt}
            K = self._block(pose, B, bv, p) if approach > p["solo_def_vmin"] else None
            if K is not None:  # cannot reach the line in time: step into the ball's path where we can
                dbg.update(phase="block", target=[round(K[0], 3), round(K[1], 3)])
                return self._goto(pose, K, p, vret, others, slow_r=0.2,
                                  allow_back=True, tag="block", back_blend=p["return_back_vx"]), dbg
            # a ball coming at goal is worth touching (a block); a slow one we might knock in: go round it
            W = self._detour(pose, G, B, p) if approach < p["solo_def_vmin"] else G
            if W is not G:
                dbg["via"] = [round(W[0], 3), round(W[1], 3)]
            return self._goto(pose, W, p, vret, others, slow_r=0.2 if W is G else 0.0, allow_back=True, tag="return",
                              back_blend=p["return_back_vx"]), dbg
        if jockey:  # face the ball, mirror it sideways, stay in the trot. Heading: turn above 10 deg off the ball,
            # let go below 5 (_head_db; 15 / 7.5 cost the defender its goal-side place in sim, 83 -> 74 %). The one-threshold 10 deg deadband before started a turn at the minimum wz
            # and dropped it on tag noise: 34 turn bursts <= 0.3 s in 243 s standing (floor run 20261202T105229Z)
            herr = wrap(math.atan2(B[1] - pose.y, B[0] - pose.x) - pose.yaw)
            bx, by = to_body(pose, *self._hold(*ahead, False, p))
            vm = min(p["goalie_vmax"], p["gait_lo"])
            return Cmd(clamp(bx, -vm, vm), by, self._head_db(herr, p["k_turn"] * herr, p, 5.0), "jockey"), \
                {"phase": "jockey", "target": tgt}
        # body parallel to the goal line: forward/back walking slides along it
        yaw_des = math.pi / 2 if abs(wrap(pose.yaw - math.pi / 2)) <= math.pi / 2 else -math.pi / 2
        if gm > 0:  # wide mouth: keep the chosen way round unless clearly the other (no flip-flop at the tie)
            if self.guard_yaw and abs(wrap(pose.yaw - self.guard_yaw)) < math.pi / 2 + 0.5:
                yaw_des = self.guard_yaw
            self.guard_yaw = yaw_des
        bx, by = to_body(pose, *self._hold(*ahead, shot, p))
        bx = clamp(bx, -p["goalie_vmax"], p["goalie_vmax"])
        herr = wrap(yaw_des - pose.yaw)
        if gm > 0:  # wide mouth: a heading deadband (15 deg) so gait wobble is not chased with turn reversals
            herr = math.copysign(max(0.0, abs(herr) - math.radians(15)), herr)
            return Cmd(bx, by, p["k_turn"] * herr, "guard"), {"phase": "guard", "target": tgt}
        # the 1v1 keeper stands on its line: the heading deadband with hysteresis (goto_db_deg), like every walk
        return Cmd(bx, by, self._head_db(herr, p["k_turn"] * herr, p), "guard"), {"phase": "guard", "target": tgt}

    def _sweep(self, pose: Pose, B, bv, others, p: dict):
        """Keeper sweep (gk_sweep_v on; Dec 2 floor, run 20261202T081924Z t 138-144 s: a dead ball just inside the
        post, attacker and keeper 0.41 m apart, each held by the body gap, the guard never clears it). The push
        direction (or None): along the goal line to the ball's side (latched), gk_sweep_deg out of the goal, so it
        never has a goalward component. Only for a ball slower than gk_sweep_v, across the mouth (|y| < half the
        mouth + ball_radius) and at most gk_sweep_depth in front of the goal line (not yet in), the keeper within
        gk_sweep_reach of it and already behind it for that push (|phi| > behind_cone_deg: no walk round a ball at
        our goal), the stage point inside the field, no other robot ahead of the ball within gk_sweep_len of its path
        by a ball + body (a ball squeezed against it squirts goalward; one level with the ball, leaning on it from
        the field side, does not block), and the keeper nearer the
        ball than the other robot or its stage clear of the body gap (opp_gap_m). Holds while the pushed ball rolls
        (gk_sweep_v + 0.25), ends once it is past the post; then guard."""
        f, on = self.f, self.sweeping
        self.sweeping = False
        if p["gk_sweep_v"] <= 0 or self.hold_goal:
            return None
        s = 1.0 if self.own_x > 0 else -1.0
        depth = abs(self.own_x) - s * B[0]
        if (math.hypot(bv[0], bv[1]) >= p["gk_sweep_v"] + (0.25 if on else 0.0)
                or abs(B[1]) >= f.goal_width / 2 + f.ball_radius or not -f.ball_radius < depth < p["gk_sweep_depth"]
                or math.hypot(pose.x - B[0], pose.y - B[1]) > p["gk_sweep_reach"]):
            return None
        sg = self.sweep_sg if on and self.sweep_sg else (1.0 if B[1] >= 0 else -1.0)
        b = math.radians(p["gk_sweep_deg"])
        u = (-s * math.sin(b), sg * math.cos(b))   # along the goal line, out of the goal
        c = f.ball_radius + f.robot_radius
        rx, ry = pose.x - B[0], pose.y - B[1]
        phi = math.atan2(rx * -u[1] + ry * u[0], rx * u[0] + ry * u[1])
        if abs(phi) < math.radians(p["behind_cone_deg"] - (15 if on else 0)):
            return None
        S = (B[0] - u[0] * (c + 0.03), B[1] - u[1] * (c + 0.03))
        if self._out(S[0], S[1], p) > 0:
            return None
        d_me = math.hypot(rx, ry)
        gap = 2 * f.robot_radius + p["opp_gap_m"] + 0.05
        for o in others:
            ahead = (o.x - B[0]) * u[0] + (o.y - B[1]) * u[1]   # a robot level with the ball does not block it
            if 0.05 < ahead < p["gk_sweep_len"] + c and abs((o.x - B[0]) * u[1] - (o.y - B[1]) * u[0]) < c + 0.03:
                return None
            if math.hypot(o.x - B[0], o.y - B[1]) <= d_me and math.hypot(o.x - S[0], o.y - S[1]) < gap:
                return None
        self.sweeping, self.sweep_sg = True, sg
        return u

    def _sweep_guard(self, pose: Pose, B, cmd: Cmd) -> Cmd:
        """Hard guard on the sweep: within reach of the ball, no velocity toward it while the contact normal (robot
        -> ball) points at our goal (a touch from the field side would knock it in); a lateral slide passes."""
        f = self.f
        gx, gy = B[0] - pose.x, B[1] - pose.y
        d = math.hypot(gx, gy)
        s = 1.0 if self.own_x > 0 else -1.0
        if d - f.ball_radius - f.robot_radius > 0.12 or s * gx <= 0.0:
            return cmd
        gx, gy = gx / d, gy / d
        c, sn = math.cos(pose.yaw), math.sin(pose.yaw)
        vx, vy = c * cmd.vx - sn * cmd.vy, sn * cmd.vx + c * cmd.vy
        vin = vx * gx + vy * gy
        if vin <= 0.0:
            return cmd
        vx, vy = vx - vin * gx, vy - vin * gy
        return Cmd(c * vx + sn * vy, -sn * vx + c * vy, cmd.wz, cmd.tag)

    def _hold(self, dx: float, dy: float, shot: bool, p: dict) -> tuple[float, float]:
        """World velocity holding a point (dx, dy) away (k_goalie, no deadband, while a shot comes). At rest it starts
        once the error asks for hold_vmin (hold_db_m + hold_vmin / k_hold away); moving it is k_hold outside the
        hold_db_m deadband, never under hold_vmin, and stops inside the deadband. Two thresholds, because with one the
        robot came to rest on the on / off step and the error counts our own last command (act_lag_s ahead): the
        command switched itself off and on on alternate ticks (floor runs 20261202T090914Z / T105229Z, jockey)."""
        if shot:
            self.hold_on = True
            return p["k_goalie"] * dx, p["k_goalie"] * dy
        d = math.hypot(dx, dy)
        v = p["k_hold"] * max(0.0, d - p["hold_db_m"])
        self.hold_on = d > p["hold_db_m"] if self.hold_on else v >= p["hold_vmin"]
        if not self.hold_on:
            return 0.0, 0.0
        k = max(v, p["hold_vmin"]) / d
        return k * dx, k * dy

    def _gk_target(self, B, bv, x_line: float, approach: float, t: float, p: dict, pose: Pose | None = None):
        """(guard point (x_line, y), a shot is coming). At rest in the middle of the mouth; shifted toward the ball
        (its predicted crossing of the guard line when it comes at goal, else toward the ball-goal-centre line) by a
        weight w that grows as the ball gets closer (gk_far_m -> gk_near_m from the goal centre, both times gk_commit) or sooner (time to
        the line gk_tgoal_s -> 0.8 s). Before a shot (no crossing predicted) the point sits gk_asym_m * (1 - w)^2 * sin(yaw) toward
        the keeper's backward side: it walks back at ~half its forward speed (max_vx_back), so this evens out the
        time to either post. Clamped to the mouth less gk_edge_m."""
        f = self.f
        # no shot coming: toward the line from the ball to the goal centre (Nov 29 floor: mirroring the ball's y
        # within ~1 m left the centre and far post open): the ball's y scaled by guard depth / ball depth, but at
        # least gk_line_min of it (gallery: the pure line point stands too central for the walk to reach a post)
        gd = abs(self.own_x - x_line)
        y_aim, T = B[1] * max(p["gk_line_min"], gd / max(gd, abs(self.own_x - B[0]))), math.inf
        if approach > 0.05 and not self.hold_goal:
            T, y_c = self._arrival(B, bv, x_line, p)
            if T < 3.0:
                y_aim = y_c
        d = math.hypot(B[0] - self.own_x, B[1])
        far, near = p["gk_far_m"] * p["gk_commit"], p["gk_near_m"] * p["gk_commit"]
        w = clamp((far - d) / max(1e-3, far - near), 0.0, 1.0)
        if T < math.inf:
            w = max(w, clamp((p["gk_tgoal_s"] - T) / max(1e-3, p["gk_tgoal_s"] - 0.8), 0.0, 1.0))
        if self.hold_goal:
            w = 0.0
        hw = f.goal_width / 2 - p["gk_edge_m"]
        sh = 0.0
        if pose is not None and T == math.inf:  # (also with the ball hidden) forward = +y at yaw +90 deg
            sh = -p["gk_asym_m"] * math.sin(pose.yaw) * (1.0 - w) ** 2
        y = clamp(w * y_aim + sh, -hw, hw)
        return (x_line, y), T < 3.0

    def _gk_ball(self, B, bv, t: float, p: dict):
        """(B, bv) for the keeper's guard-line target: with gk_lag_s on, the ball estimate of gk_lag_s ago (the oldest
        kept while the history is shorter), so a quick change of direction beats the keeper the way it beats a human
        one; the current ball while it is hidden (hold_goal) or with gk_lag_s 0."""
        lag = p["gk_lag_s"]
        if lag <= 0 or self.hold_goal or not self.bh:
            return B, bv
        old = self.bh[0]
        for h in self.bh:
            if h[0] > t - lag:
                break
            old = h
        return old[1], old[2]

    def _block(self, pose: Pose, B, bv, p: dict):
        """Earliest point on the ball's path to our goal that we reach before the ball, if the guard line
        is not reachable in time; None when the line is (or nothing is) reachable."""
        T, _y = self._arrival(B, bv, self.own_x, p)
        if T == math.inf:
            return None
        v = 0.9 * min(p["max_vx"], p["return_vx"])

        def eta(Q):
            d = math.hypot(Q[0] - pose.x, Q[1] - pose.y)
            turn = abs(wrap(math.atan2(Q[1] - pose.y, Q[0] - pose.x) - pose.yaw)) if d > 0.15 else 0.0
            return p["act_lag_s"] + d / v + turn / p["max_wz"]

        s = 1.0 if self.own_x > 0 else -1.0
        line = self._ball_at(B, bv, self._arrival(B, bv, self.own_x - s * p["goalie_dist"], p)[0], p)
        if eta(line) <= T:
            return None
        tau = 0.2
        while tau < T:
            Q = self._ball_at(B, bv, tau, p)
            if eta(Q) <= tau:
                return self._clamp_field(Q, p)
            tau += 0.1
        return None

    def _detour(self, pose: Pose, G, B, p: dict):
        """Walking back to G with the ball in the way: pass it at clearance on our side of the path."""
        f = self.f
        clear = f.ball_radius + f.robot_radius + p["clear_margin"]
        R = (pose.x, pose.y)
        ux, uy = unit(G[0] - R[0], G[1] - R[1])
        along = (B[0] - R[0]) * ux + (B[1] - R[1]) * uy
        if seg_dist(R, G, B) >= clear or along <= 0:
            return G
        lat = -(B[0] - R[0]) * uy + (B[1] - R[1]) * ux  # ball left (+) or right of the path
        side = -1.0 if lat > 0 else 1.0
        for sd in (side, -side):
            W = (B[0] - uy * sd * 1.3 * clear, B[1] + ux * sd * 1.3 * clear)
            if self._out(W[0], W[1], p) <= 0.0:
                return W
        return self._clamp_field(W, p)

    # ------------------------------------------------------------------ output shaping
    def _pace(self, pose: Pose, B, want: Cmd, p: dict) -> Cmd:
        """Cap the closing speed toward the ball: max_vx at contact_slow_m surface gap, falling
        linearly to contact_vx at touch. A pass at a wide angle gets up to twice the cap."""
        if want.vx <= p["contact_vx"] or p["contact_slow_m"] <= 0:
            return want
        f = self.f
        dx, dy = B[0] - pose.x, B[1] - pose.y
        gap = math.hypot(dx, dy) - f.ball_radius - f.robot_radius
        bear = math.cos(wrap(math.atan2(dy, dx) - pose.yaw))
        if gap >= p["contact_slow_m"] or bear <= 0.0:  # far enough, or the ball is behind us
            return want
        cap = p["contact_vx"] + max(0.0, gap) / p["contact_slow_m"] * max(0.0, p["max_vx"] - p["contact_vx"])
        cap /= max(bear, 0.5)
        if want.vx <= cap:
            return want
        self.slow = True
        return Cmd(cap, want.vy, want.wz, want.tag)

    def _gait_dbg(self, dbg: dict) -> None:
        """Gait commitment event: "held" fast through a dip, "forced" down by a real slow-down, or "gated" (kept in
        trot by the fast-gait entry gate; dbg "gate" says why)."""
        if self.gait_note:
            dbg["gait"] = self.gait_note
            if self.gait_note == "gated":
                dbg["gate"] = self.gate_why

    def _fast_gate(self, pose: Pose, dbg: dict, carry_ball, others, p: dict, ball=None) -> None:
        """Fast-gait entry gate (fast_gate_deg on): set self.gate_why to why an up-shift now would not be a clean
        straight run, or None. The fast gait tips the robot when it turns, brakes or changes gait (Dec 2 step trials:
        straight 11-13 deg, trot 6-7; run 7: 14.4 gait crossings/min, max tilt 35.7 deg), so it is entered only with
        the aim (dbg target) within fast_gate_deg of the nose, gate_run_m of run ahead (attack, carry_ball given: to
        the meeting point, or to the goal when carrying), the ball >= gate_ball_m away unless we carry it with ball
        and goal within fast_gate_deg of the nose, no fence within gate_fence_m ahead of the body and no robot within
        gate_opp_m. (|wz| <= gate_wz is checked in _gait, on the command itself.)
        gait_mode gallop: always on, with the gal_* thresholds (gal_wz in _gait), and while fast the wider *_out
        ones: there _gallop drops to trot on any reason (it is also the exit test)."""
        gal = p["gait_mode"] == "gallop"
        if p["fast_gate_deg"] <= 0 and not gal:
            self.gate_why = None
            return
        f, g = self.f, math.radians(p["fast_gate_deg"])
        run_m, ball_m, fence_m, opp_m = p["gate_run_m"], p["gate_ball_m"], p["gate_fence_m"], p["gate_opp_m"]
        if gal:   # entry thresholds, or (already fast) the wider leave thresholds: no flapping at one edge
            sx = "_out" if self.fast else ""
            g = math.radians(p["gal" + sx + "_deg"])
            run_m, ball_m = p["gal_run" + sx + "_m"], p["gal_ball" + sx + "_m"]
            fence_m, opp_m = p["gal_fence" + sx + "_m"], p["gal_opp" + sx + "_m"]
        tgt = dbg.get("target")
        if not tgt:
            self.gate_why = "nodata"
            return
        herr = abs(wrap(math.atan2(tgt[1] - pose.y, tgt[0] - pose.x) - pose.yaw))
        run = math.hypot(tgt[0] - pose.x, tgt[1] - pose.y)
        why = None
        if carry_ball is not None:   # attack: the straight run ends at the meeting point
            P = dbg.get("intercept") or carry_ball
            run = math.hypot(P[0] - pose.x, P[1] - pose.y)
        B = carry_ball if carry_ball is not None else ball
        if B is not None and math.hypot(B[0] - pose.x, B[1] - pose.y) < ball_m:
            G = self._aim(B, p, self.att_x)
            gerr = abs(wrap(math.atan2(G[1] - pose.y, G[0] - pose.x) - pose.yaw))
            berr = abs(wrap(math.atan2(B[1] - pose.y, B[0] - pose.x) - pose.yaw))
            if carry_ball is None or gerr >= g or berr >= g:
                why = "ball"
            else:   # carrying it straight at the goal: the run is to the goal
                run = math.hypot(G[0] - pose.x, G[1] - pose.y)
        if gal and B is not None:   # gallop: the touch zone trots, the carry on the dribble line included (no fast
            near = math.hypot(B[0] - pose.x, B[1] - pose.y) < ball_m   # ball contact); a ball behind us (walking
            if why == "ball" and carry_ball is None and berr > math.pi / 2:   # back) is no touch; an approach's
                why = None                                     # fast run ends at the touch zone, not at the ball
            elif carry_ball is not None and near:
                why = "ball"
            elif why is None and carry_ball is not None and not self.fast:
                run -= p["gal_ball_out_m"]
        if why is None and herr >= g:
            why = "heading"
        if why is None and run < run_m:
            why = "short"
        if why is None:   # free floor ahead of the body, to the fence (the field rectangle)
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            ahead = min((f.length / 2 - pose.x * math.copysign(1, c)) / abs(c) if abs(c) > 1e-6 else math.inf,
                        (f.width / 2 - pose.y * math.copysign(1, s)) / abs(s) if abs(s) > 1e-6 else math.inf)
            if ahead - f.robot_radius < fence_m:
                why = "fence"
        if why is None and any(math.hypot(o.x - pose.x, o.y - pose.y) < opp_m for o in others):
            why = "robot"
        self.gate_why = why

    # ---- gait_mode: the gait as a decision (gallop / trot); auto passes through both untouched
    def _gait_p(self, p: dict) -> dict:
        """The tick's parameters by gait_mode: trot caps max_vx at gait_lo (never the fast gait); gallop, while in or
        committing to the fast gait (state of the last tick), applies gait_tune "fast": each value replaces the
        setting but never loosens it (min; a setting at 0 = off / same as accel takes the value), a lookahead is never
        shortened (max). auto: p itself."""
        mode = p["gait_mode"]
        if mode == "trot":
            return {**p, "max_vx": min(p["max_vx"], p["gait_lo"])}
        if mode != "gallop" or not (self.fast or self.want_fast_t is not None or self.out.vx > p["gait_lo"]):
            return p   # (out.vx above the band floor: still ramping down out of the fast gait)
        q = dict(p)
        for k, v in p["gait_tune"].get("fast", {}).items():
            cur = p[k] or (p["accel_vx"] if k == "decel_vx" else 0.0)
            q[k] = max(cur, v) if k.startswith("dribble_look") else min(cur, v) if cur > 0 else v
        return q

    def _gallop(self, want: Cmd, dbg: dict, p: dict) -> Cmd:
        """gait_mode gallop, after the guards and _fast_gate (gal_* thresholds; while fast the *_out ones): the brain
        picks the gait instead of inheriting it from the wanted vx. Room (no gate reason) in a running phase
        (GALLOP_PHASES) and a want >= gal_up_vx: command gal_vx (one fast speed; the fast gait walks ~0.6 m/s from
        0.6 up, more command only tilts more). No room (touch zone, turn, fence, robot, short run, another phase, a
        want that a guard / arrival / the ball law cut (self.slow: never lifted past a guard), our pose older than
        pose_turn_s): trot, vx <= gait_lo; already fast, that is a real slow-down, so the gait commitment lets it
        down-shift now (dbg gate = why). Stopping / backing up passes untouched (_gait
        down-shifts a want <= 0.02 at once). The up-shift still waits gait_up_s and gait_hold_s (_gait)."""
        if p["gait_mode"] != "gallop" or want.vx <= 0.02:
            return want
        why = (self.gate_why or ("phase" if dbg.get("phase") not in GALLOP_PHASES else None)
               or ("slow" if self.slow else None) or ("pose" if self.pose_age > p["pose_turn_s"] else None))
        if why:
            self.gate_why, dbg["gate"] = why, why
            self.slow |= self.fast
            return want if want.vx <= p["gait_lo"] else Cmd(p["gait_lo"], want.vy, want.wz, want.tag)
        if want.vx >= p["gal_up_vx"] and p["max_vx"] >= p["gait_hi"]:
            v = min(p["max_vx"], p["gal_vx"])   # one fast speed: more command walks no faster, tilts more
            return want if v == want.vx else Cmd(v, want.vy, want.wz, want.tag)
        return want

    def _gait(self, want: Cmd, t: float, p: dict) -> Cmd:
        """The walker hard-switches gait at vx 0.5 (no blend, no hysteresis): keep the forward target out of
        (gait_lo, gait_hi). Below the band unless the want reaches gait_hi; once fast, stay >= gait_hi while the want
        is above the band middle. An up-shift waits gait_hold_s after the last down-shift and needs the want >=
        gait_hi for gait_up_s. Commitment: a fast stint lasts >= gait_min_fast_s; inside it a want below the middle
        is held at gait_hi (the turn gives way: |wz| <= max_alat / vx) unless it is a real slow-down (vx <= 0.02:
        stop, turn on the spot, reverse; or self.slow: a guard, the ball close, arrival, own tag hidden), which
        down-shifts at once and is counted (gait_forced, dbg gait "forced")."""
        lo, hi = p["gait_lo"], p["gait_hi"]
        v = min(want.vx, p["max_vx"])
        wz, self.gait_note = want.wz, None
        gal = p["gait_mode"] == "gallop"
        if not self.fast and v >= hi and (p["fast_gate_deg"] > 0 or gal):  # entry gate: a clean straight run only
            why = self.gate_why or ("turn" if abs(wz) > p["gal_wz" if gal else "gate_wz"] else None)
            if why:   # trot for now; the gait_up_s wait starts once the run is clean
                self.gate_why, self.gait_note, v = why, "gated", lo
        self.want_fast_t = (t if self.want_fast_t is None else self.want_fast_t) if v >= hi else None
        if self.fast and v < 0.5 * (lo + hi):
            if t - self.fast_t < p["gait_min_fast_s"] and v > 0.02 and not self.slow:
                self.gait_note, v = "held", hi
                ac = p["max_alat"]
                if ac > 0:   # the committed speed keeps its gait; the turn gives way instead of the speed
                    wz = clamp(wz, -ac / hi, ac / hi)
            else:
                if t - self.fast_t < p["gait_min_fast_s"]:
                    self.gait_note = "forced"
                    self.gait_forced += 1
                self.fast, self.upshift_t = False, t + p["gait_hold_s"]
        elif (not self.fast and v >= hi and t >= self.upshift_t and p["max_vx"] >= hi
              and t - self.want_fast_t >= p["gait_up_s"]):
            self.fast, self.fast_t = True, t
        if self.fast:
            v = max(v, hi)
        elif v > lo:
            v = lo
        return want if (v, wz) == (want.vx, want.wz) else Cmd(v, want.vy, wz, want.tag)

    def _smooth(self, want: Cmd, dt: float, p: dict, t: float) -> Cmd:
        """The last stage of every path: want -> the Cmd sent (self.out), recorded in hist for _predict. In order: a
        pose older than pose_turn_s gets wz 0 and no speed-up or reversal; a small forward <-> backward change
        waits vx_reversal_hold_s at zero (off by default; a fence guard's command passes); shape's centripetal cap
        is put on the want so the gait band sees the capped speed; _gait; shape; and a vx the ramp leaves inside
        (gait_lo, gait_hi) steps to one edge of the band."""
        o = self.out
        if p["pose_turn_s"] > 0 and self.pose_age > p["pose_turn_s"]:  # stale pose: no new turn, no speed-up
            want = Cmd(clamp(want.vx, min(0.0, o.vx), max(0.0, o.vx)), clamp(want.vy, min(0.0, o.vy), max(0.0, o.vy)),
                       0.0, want.tag)
        sg = 1.0 if want.vx > 0.02 else -1.0 if want.vx < -0.02 else 0.0
        if sg and self.vx_sg and sg != self.vx_sg and abs(want.vx) < 0.2 and not self.fenced:  # small reversal
            self.vx_flip_t = t if self.vx_flip_t is None else self.vx_flip_t
            if t - self.vx_flip_t < p["vx_reversal_hold_s"]:
                want = Cmd(0.0, want.vy, want.wz, want.tag)
                sg = 0.0
        else:
            self.vx_flip_t = None
        if sg:
            self.vx_sg = sg
        ac, w = p["max_alat"], max(abs(clamp(want.wz, -p["max_wz"], p["max_wz"])), abs(o.wz))
        if ac > 0 and abs(want.vx) * w > ac:  # shape's turn cap, seen by the gait band too
            want = Cmd(math.copysign(ac / w, want.vx), want.vy, want.wz, want.tag)
        want = self._gait(want, t, p)
        self.out = shape(want, o, dt, p)
        lo, hi = p["gait_lo"], p["gait_hi"]
        if lo < self.out.vx < hi:  # step across the band instead of ramping through it
            v = hi if want.vx >= hi else lo if want.vx <= lo else self.out.vx
            if ac > 0 and v * abs(self.out.wz) > ac:  # turning: the slow side of the band
                v = lo
            self.out = Cmd(v, self.out.vy, self.out.wz, self.out.tag)
        self.hist.append((t, self.out.vx, self.out.vy, self.out.wz))
        if self.hist[0][0] <= t - 2.0:   # (_predict looks back <= 2 s; a long pose_stale stop never calls it)
            self.hist = [hc for hc in self.hist if hc[0] > t - 2.0]
        return self.out


class Coach:
    """1v1: one decision per tick for both robots (notes/1v1-design.md). update(world, params) -> {robot id:
    per-call params for Brain.decide}; {} (not two robots on the field, or no ball) leaves each brain to play alone.
    An occluded robot stays in the plan (it stands still) but never attacks: the robot that sees itself does.
    - Possession (blue / red / loose, with hysteresis): gained after gap < poss_in_m with the ball within 50 deg of
      the nose for poss_dwell_s (the other robot not as close); lost (always to loose) after 0.2 s of gap > poss_out_m
      (not while a just-touched ball runs ahead), ball > 90 deg off the nose, the other robot as close, or the ball
      receding > 0.7 m/s.
    - Two tasks. The owner, or "first" on a loose ball (lower ETA, with hysteresis), attacks (coach_aim_y: the side
      of the mouth away from the other robot). The other defends: J = jockey_m goal-side of the ball on the ball ->
      own goal line, clamped to the guard line (= keeper); far from J it walks back (Brain._defend).
    Uses the brains' own ETA (_dr_eta at their last command) and shadow point."""

    def __init__(self, brains: dict, field: Field):
        self.b, self.f = brains, field
        self.reset()

    def reset(self) -> None:
        # poss: the owner's id or "loose"; changes: times the ball changed owner (sim_eval)
        self.poss, self.last_owner, self.changes = "loose", None, 0
        self.cand: dict = {}       # id -> since when it meets the gain condition
        self.lose_t = None         # since when the owner meets a lose condition
        self.touch: dict = {}      # id -> last touch
        self.first, self.first_t = None, -1e9   # who plays a loose ball, since when
        self.aim: dict = {}        # id -> aim y in the attacked mouth

    def possession(self, t: float, poses: dict, B, bv, p: dict) -> str:
        """Ball owner id or "loose", with hysteresis; never owner -> owner directly. `poses`: the live robots (an
        owner no longer among them has lost the ball)."""
        if self.poss != "loose" and self.poss not in poses:
            self.poss, self.lose_t, self.cand = "loose", None, {}
        c = self.f.ball_radius + self.f.robot_radius
        g = {k: math.hypot(q.x - B[0], q.y - B[1]) - c for k, q in poses.items()}
        off = {k: abs(wrap(math.atan2(B[1] - q.y, B[0] - q.x) - q.yaw)) for k, q in poses.items()}
        for k in poses:
            if g[k] < 0.03:
                self.touch[k] = t
        if self.poss in poses:
            k, q = self.poss, poses[self.poss]
            other = [j for j in poses if j != k]
            sp = math.hypot(bv[0], bv[1])
            ahead = (t - self.touch.get(k, -1e9) < 0.6 and sp > 0.05
                     and abs(wrap(math.atan2(bv[1], bv[0]) - q.yaw)) < math.radians(40))  # a dribbled ball runs ahead
            ux, uy = unit(B[0] - q.x, B[1] - q.y)
            lose = ((g[k] > p["poss_out_m"] and not ahead) or off[k] > math.pi / 2 or bv[0] * ux + bv[1] * uy > 0.7
                    or any(g[j] < p["poss_in_m"] for j in other))
            self.lose_t = (self.lose_t if self.lose_t is not None else t) if lose else None
            if self.lose_t is not None and t - self.lose_t >= 0.2:
                self.poss, self.lose_t, self.cand = "loose", None, {}
            return self.poss
        for k in poses:
            ok = g[k] < p["poss_in_m"] and off[k] < math.radians(50) and all(
                g[j] >= p["poss_in_m"] for j in poses if j != k)
            self.cand[k] = (t if self.cand.get(k) is None else self.cand[k]) if ok else None
            if ok and t - self.cand[k] >= p["poss_dwell_s"]:
                self.changes += k != self.last_owner
                self.poss = self.last_owner = k
                self.cand = {}
                break
        return self.poss

    def _eta(self, k, q: Pose, B, bv, p: dict) -> tuple[float, tuple]:
        """(seconds, meeting point) for robot k: fixed point of 'ball after our ETA'."""
        br, P, e = self.b[k], B, 0.0
        for _ in range(3):
            e = br._dr_eta(q, P, br._dr_dir(P, p), p)
            P = br._ball_at(B, bv, min(3.0, e), p)
        return e, P

    def _aim_y(self, k, br: Brain, q: Pose, B) -> float:
        """Aim y in the attacked mouth: the side whose line from the ball passes the opponent widest (kept unless the
        other side is 0.1 m wider): the dribble goes round a shadow standing on the ball-goal line."""
        f = self.f
        a = f.goal_width / 2 - f.ball_radius - 0.08
        gx = br.att_x
        w = {y: seg_dist(B, (gx, y), (q.x, q.y)) for y in (-a, a)}
        side = self.aim.get(k, a if w[a] >= w[-a] else -a)
        if w[-side] > w[side] + 0.1:
            side = -side
        self.aim[k] = side
        return side

    def update(self, world: World, params: dict) -> dict:
        """{robot id: {coach_task: attack | defend, coach_why, coach_adv (s by which this robot reaches the ball
        before the other), coach_poss, and for the attacker coach_aim_y}}: the caller adds each dict to that
        robot's params for Brain.decide. {} unless exactly two of the brains' robots were seen within opp_keep_s
        and the ball within ball_stale_s."""
        p = merged(params)
        t, ball = world.t, world.ball
        # Every robot on the field (seen within opp_keep_s) is in the plan: an occluded one (keeper under the goal
        # frame) stands still, its brain stopped, so the other keeps its 1v1 task and treats it as the other player.
        # Only a robot that sees itself (pose_stale_s: "live") can own the ball or be first to it.
        ids = [k for k in self.b if k in world.robots and t - world.robots[k].t < p["opp_keep_s"]]
        if len(ids) != 2 or ball is None or t - ball.t > p["ball_stale_s"]:
            self.poss = "loose"
            return {}
        live = [k for k in ids if t - world.robots[k].t <= p["pose_stale_s"]]
        poses = {k: world.robots[k].pose for k in ids}
        B, bv = (ball.x, ball.y), (ball.vx, ball.vy)
        poss = self.possession(t, {k: poses[k] for k in live}, B, bv, p)
        eta = {k: self._eta(k, poses[k], B, bv, p) for k in ids}
        a, o = ids
        # "first" plays a loose ball. The owner is first. With no first among the live robots: the lower ETA (within
        # 0.2 s: not the last owner). Otherwise it changes only to a robot first_hyst_s quicker, after first_hold_s.
        if poss in ids:
            self.first = poss
        elif self.first not in live:
            if len(live) == 2:
                d = eta[a][0] - eta[o][0]
                self.first = (o if a == self.last_owner else a) if abs(d) < 0.2 else (a if d < 0 else o)
            elif live:
                self.first = live[0]
            self.first_t = t
        else:
            j = o if self.first == a else a
            if (j in live and eta[j][0] < eta[self.first][0] - p["first_hyst_s"]
                    and t - self.first_t >= p["first_hold_s"]):
                self.first, self.first_t = j, t
        out = {}
        for k in ids:
            j, br, q = (o if k == a else a), self.b[k], poses[k]
            adv = eta[j][0] - eta[k][0]
            task, why = "attack", "on the ball" if poss == k else "first to the loose ball"
            if poss != k and self.first != k:
                task, why = "defend", "goal-side: on the line" if br._shadow(B, p)[1] else "goal-side shadow"
            out[k] = {"coach_task": task, "coach_why": why, "coach_adv": round(adv, 2), "coach_poss": poss}
            if task == "attack":
                out[k]["coach_aim_y"] = self._aim_y(k, br, poses[j], B)
        return out

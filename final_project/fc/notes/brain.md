# Brain and sim design notes (from 2026-11-23)

> **Status:** Brain and sim design notes with the experiments behind the tuning numbers, Nov 23 - Dec 1, 2026. **Historical**: `brain.py`'s module doc is the current map; read this for why a number is what it is.

**Superseded since (Dec 1 night): `brain.py`'s module doc is the current map; the sections below are dated history.**
Deleted Dec 1: `wall_wait` (the stuck-fence-ball wait), the Coach challenge task (Coach tasks now attack / defend), the
dribble shot and long shot, the keeper shuffle and jockey sway. `shape(ramp_stop=…)` is gone: every zero ramps at
decel except the app's instant stops (`App._decide`). Fence stop line = min(robot_radius, margin), no push-away; guards
never flip vx. A lost robot stays an obstacle for `opp_keep_s` 4 s (eye `KEEP_ROBOT_S` 4, was 1 s).

## The brain now (2026-11-27)

One brain, two presets. `brain.py`'s module doc is the map (system overview, the ~13 settings that matter); every other
number is a fixed constant in `brain.TUNE`, found by the experiments below. `sim_eval --set k=v` can still try any
TUNE value offline; the app only accepts the settings.

- **Attack = dribble** (v3 + fences + long shot): meet the ball where it will be, pure pursuit bounded by lateral
  acceleration, line mode behind the ball, dead-centre hard hits (closing 0.55 m/s), shot / long shot near the goal.
- **Defend = keeper**: shuffle in the middle of the mouth, shift toward a threatening ball, walk back / block / go
  round a slow ball, clear a slow ball in front of goal (the push controller, `_clear_push`).
- **Roles**: two robots tracked -> the **Coach** assigns tasks (the app runs it in play / match since Nov 27). Alone
  (vs a human) -> the solo rules, with the contested-ball model, hard roles under pressure, dead reckoning through tag
  dropouts and the wide-mouth keeper. "Alone" = no Coach task this tick.
- **Safety on every command**: fence margin + braking cap + bank shots + post wall, anti-ram (any other robot,
  closing speed), blind walk <= `blind_max_m` 1 m, contact pace, gait band, rate limits (`shape`).
- Presets: `play` (the demo brain, max_vx 0.75) and `slow` (0.15 m/s), both under a walker cap of 1.5.
- `python -m fc.sim_eval [--preset slow play] [--set k=v ...] [--field k=v ...] [--scen ...]`.

## Simplification (2026-11-27)

Owner concern: ~20 presets, `_base` inheritance and brain code for losing experiments. Removed (git history keeps
them): presets other than `play` / `slow` (dribble, dribble-v2, dribble-fast, vs-human, match, show, athletic,
fast-light, fast-side, fast-play(-robot), fast, push, headbutt, learn, stock-hh-*, u6-hh-*), `_base`, and from the
brain: headbutt, the planned approach (`plan`, Dubins paths), coast, `yaw_learn`, the off-centre push (`push_side_m`),
`cruise_v` / `gait_down_v`, `gk_out`, `solo_zone`, the facing goalie, ball-lost search, the cost-based 1v1 roles (the
Coach replaced them), the non-dribble attack (`_intercept`) and every "0 = off" toggle of a feature play uses.
`push_vx` / `return_vx` / `goalie_vmax` were equal to max_vx in play (0.75): push = max_vx; the keeper / return caps
stay 0.75 constants, so `set max_vx=0.9 wall_brake=0.5` = the old dribble-fast. Show settings moved to params.json.
brain.py 2189 -> 1449 lines (the module doc 250 -> 40). **`slow` changed on purpose**: it ran the Nov 23 push brain with no fence margin; it is
now the play brain at 0.15 m/s (sim: 40 s goals 71 % -> 56 %, would-tip fence events in wall balls 53 -> 0).

Parity (`--floor25`, errors ON, 200 seeds, 24 x 3 min, same seeds; play = vs-human alone, = match with two robots).
Every single-robot row is **identical** to vs-human (bit for bit). 1v1 differs from match only in the 1.4 % of ticks
without a Coach task (the other robot's tag lost > 1.5 s, or the ball unseen > 1 s), where play now uses its vs-human
rules; at 96 x 3 min: match 4.5 goals/3 min (4.7 with a 1e-7 perturbation of `aggression`), play 4.8 (4.9); fenced
field 4.0 vs 3.9.

Default field 2.68 x 2.19:

| | dribble (before) | vs-human (before) | match (before) | **play** (after) |
|---|---|---|---|---|
| solo push: goals <=40 s / median s | 185/200 (92%), 8.3 s | 191/200 (96%), 8.1 s | 185/200 (92%), 8.3 s | 191/200 (96%), 8.1 s |
| solo: fence contacts / tips | 4 / 1 | 1 / 1 | 4 / 1 | 1 / 1 |
| keeper (defend): saves, lateral err | 192/200 (96%), 0.10/0.24 | 200/200 (100%), 0.10/0.21 | 192/200 (96%), 0.10/0.24 | 200/200 (100%), 0.10/0.21 |
| wall balls: goals, median s | 128/146, 20.4 | 123/146, 20.5 | 128/146, 20.4 | 123/146, 20.5 |
| wall balls: fence contacts / tips / traps | 16 / 3 / 210 | 15 / 2 / 203 | 16 / 3 / 210 | 15 / 2 / 203 |
| moving ball: hit / toward / goal | 185/183/107 of 200 | 187/182/111 of 200 | 185/183/107 of 200 | 187/182/111 of 200 |
| scripted human: robot goals / conceded /3 min | 5.4 / 8.2 | 3.8 / 7.2 | 5.4 / 8.2 | 3.8 / 7.2 |
| vsH dribbler: for / against /3 min | 3.1 / 4.3 | 2.5 / 8.3 | 3.1 / 4.3 | 2.5 / 8.3 |
| vsH dominant: for / against /3 min | 0.8 / 14.2 | 1.1 / 12.9 | 0.8 / 14.2 | 1.1 / 12.9 |
| 1v1 (24 x 3 min): goals /3 min | 1.4-2.0 (3.5) | 2.4-2.2 (4.6) | 1.9-2.5 (4.3) | 2.0-2.8 (4.8) |
| 1v1: deadlocks / traps | 8 / 156 | 3 / 151 | 1 / 185 | 1 / 186 |
| 1v1: bumps /3 min, closing mean / max | 22.3, 0.41 / 1.25 | 22.5, 0.46 / 1.21 | 14.8, 0.19 / 0.63 | 14.1, 0.19 / 0.63 |
| 1v1: goal-side in opp. possession, task changes /min | 52%, 0.0 | 53%, 0.0 | 56%, 16.1 | 58%, 16.8 |

Fenced floor field 3.36 x 2.70 (`--field length=3.36 width=2.70`):

| | dribble (before) | vs-human (before) | match (before) | **play** (after) |
|---|---|---|---|---|
| solo push: goals <=40 s / median s | 194/200 (97%), 9.7 s | 193/200 (96%), 9.7 s | 194/200 (97%), 9.7 s | 193/200 (96%), 9.7 s |
| keeper (defend): saves, lateral err | 192/200 (96%), 0.10/0.24 | 200/200 (100%), 0.10/0.21 | 192/200 (96%), 0.10/0.24 | 200/200 (100%), 0.10/0.21 |
| wall balls: fence contacts / tips / traps | 20 / 10 / 197 | 18 / 11 / 197 | 20 / 10 / 197 | 18 / 11 / 197 |
| vsH dribbler: for / against /3 min | 2.3 / 4.4 | 1.6 / 5.3 | 2.3 / 4.4 | 1.6 / 5.3 |
| vsH dominant: for / against /3 min | 1.0 / 11.9 | 0.3 / 10.2 | 1.0 / 11.9 | 0.3 / 10.2 |
| 1v1 (24 x 3 min): goals /3 min | 2.3-2.1 (4.4) | 1.4-2.2 (3.6) | 2.2-2.1 (4.3) | 2.1-2.0 (4.1) |
| 1v1: deadlocks / traps | 11 / 120 | 12 / 126 | 2 / 145 | 1 / 143 |
| 1v1: bumps /3 min, closing mean / max | 19.6, 0.50 / 1.22 | 17.1, 0.51 / 1.22 | 12.0, 0.22 / 0.60 | 11.8, 0.22 / 0.69 |

Still true from the vs-human round: the vs-human rules pay against the "dominant" human (wins the ball anyway) and
cost goals against the "dribbler" human (one the robot can contest). Speed ladder step 0.9 (`set max_vx=0.9
wall_brake=0.5`, default field): solo 92 %, 7.5 s; dribble-fast before: 93 %, 7.8 s.

Review fixes (Nov 27, same runs, `--floor25`): every single-robot row above is unchanged bit for bit (the 1 m blind
bound never binds at max_vx 0.75: 1 s full speed + 0.5 s at 0.6x = 0.98 m). Anti-ram now runs whenever another robot is
seen within `opp_keep_s` 4 s (not only with a Coach task), counts the other robot's closing speed (low-passed from its
fixes) and keeps a lost robot as an obstacle. Lowering the 0.8 m/s^2 braking constant alone did not help (0.4: max
closing 0.84 at 1.4). 1v1 default field, 72 x 3 min, before -> after:

| max_vx | bumps /min | closing mean / max | bumps > 0.5 m/s | goals /3 min | goal-side |
|---|---|---|---|---|---|
| 0.75 | 4.9 -> 4.5 | 0.19 / 0.78 -> 0.15 / 0.60 | 17 -> 5 | 4.8 -> 4.5 | 57% -> 54% |
| 1.0 | 5.2 -> 4.6 | 0.19 / 0.86 -> 0.15 / 0.64 | 25 -> 7 | 4.7 -> 5.0 | 50% -> 52% |
| 1.4 | 5.6 -> 5.0 | 0.19 / 0.82 -> 0.15 / 0.79 | 31 -> 12 | 4.2 -> 4.8 | 45% -> 48% |

The fastest remaining bumps at 1.4 mostly involve a robot without a Coach task (stale tag / pose_stale stop): one
robot walks into a standing one at 0.6-0.8 m/s. Not analysed further.

## History (experiments, newest last; knobs named below were removed on Nov 27 unless brain.py still has them)

### Senior-review fixes (2026-11-23)

- **`yaw_learn` off by default.** Rate is 0.02 when enabled. It learns only from clean 0.6 s windows: forward, `|wz| < 0.25`, `|vy| < 0.03`, no ball or robot nearby, not pushing/charging/unsticking, and it moved at least half the commanded distance. The total correction is clamped to ±`yaw_learn_max_deg` (20). `reset(forget_yaw=True)` clears it. Measured over 6 × 3 min 1v1:
  - No tag bias: max residual 1.3° (the old learner injected up to 19–44°).
  - Learning is slow: a constant 15° bias only reaches a median 9.9° residual after 3 min, and the sim's facing-dependent bias is not helped (p90 14.6° vs 11.0° off).
  - **A constant bias is better fixed by calibrating the eye's yaw offset from the `step` test.**
- **Orbit side** is held for `orbit_hold_s` (2 s). Waypoints up to `orbit_slack` (0.10 m) outside the margin are clamped in instead of rejected.
- **Calmer steering:** `k_turn` 1.5, `accel_wz` 2.0.

### sim_eval (40 seeds, 8×3 min; `--set accel_wz=2.0 yaw_learn=0` until params.json changes)

| | before, ON | after, ON | after, OFF |
|---|---|---|---|
| solo push ≤40 s | 95%, median 15 s | **100%**, median 17 s | 100%, 12 s |
| solo headbutt | 50% | 25% | 58% |
| goalie, sideways / facing | 98% / 98% | **98% / 98%** | 100% |
| 1v1 goals/3 min, blue–red | 2.0–2.8 | **0.8–1.8** | 3.1–1.9 |
| deadlocks / traps | 0 / 8 | **0** / 15 | 0 / 8 |
| wz reversals/min | 20.0 | 13.7 | 12.1 |
| fast wz reversals (<1 s apart)/min | 3.6 | **0.9** | 1.5 |
| orbit side flips/min | 10.9 | **2.5** | 3.6 |

Why 1v1 goals and headbutt fell (A/B, 16 matches): the old fast learner was hiding the sim's ±10° tag bias.
- With `yaw_learn` off in both brains, the new brain scores about the same as the old one and has fewer stalls (2 vs 8 before the trap fix).
- `k_turn` 1.5 costs about 25% of 1v1 goals and most of headbutt's line-ups. With the old gains, the new brain's headbutt gets 36/40 with errors OFF.

Rerun after the floor `step` test gives real numbers for bias and lag.

### Fast play (2026-11-23)

**Sim walker model** (`sim_*`, from [fast-gait.md](fast-gait.md)): vx gain 0.92 up to cmd 0.3, trot saturating to 0.36 m/s at 0.49, fast gait from cmd 0.5 (0.62 / 0.73 / 0.86 / 1.14 at 0.6 / 0.75 / 1.0 / 1.5), backward capped at 0.3, wz clipped at 2.0. Fast gait adds ±0.5 rad/s yaw wobble; each gait switch adds a short random yaw kick. The existing 0.15 s lag already gives the measured stop (0.10–0.11 m from 0.73 m/s). `sim_speed_curve: 0` restores plain gains. The sim also logs first touches of the ball (`sim.contacts`, robot speed) and robot–robot touches (`sim.bumps`).

**Brain knobs** (defaults leave today's 0.3 m/s play unchanged):
- `gait_band`, `gait_lo` 0.45, `gait_hi` 0.6, `gait_hold_s`: forward commands never sit in (0.45, 0.6); the output steps across the band.
- `contact_vx`, `contact_slow_m`: closing speed toward the ball ramps from `max_vx` down to `contact_vx` inside the slow zone.
- `decel_vx`, `decel_wz`: separate rates toward zero (quick braking; damped turn reversals).
- `goalie_vmax` (guard), `return_vx` (walk back to goal).

**Preset `config/presets/fast-play.json`** (40 seeds, 16 × 3 min, errors ON):

| | base | fast-play |
|---|---|---|
| solo push, median | 100%, 16.8 s | 100%, **11.9 s** |
| goalie saves (sideways / facing) | 98% / 98% | 100% / 100% |
| 1v1 goals/3 min, total | 2.4 | 2.3 |
| deadlocks | 0 | 0 |
| fast wz reversals/min, side flips/min | 1.0, 2.3 | 1.8, 3.7 |
| contact speed mean / p90, share > 0.45 | 0.17 / 0.27, 0% | **0.29 / 0.40, 6%** |
| robot bumps/3 min, closing mean / max | 14, 0.18 / 0.48 | 25, 0.36 / 0.84 |
| 1v1 mean robot speed | 0.16 | 0.23 |
| gait switches/min, time in band | 0, 0% | 15, 0% |

Missed targets and why:
- **Solo ≤ 10 s:** fast-play reaches 11.9 s (9.0 s with errors OFF). Dribbling is capped by contact speed (about 0.32 m/s, continuous contact), and approach time is limited by turning. `accel_wz` 4 without `decel_wz` gives about 10.5 s but about 2.3 fast wz reversals/min, which breaks the jitter limit.
- **1v1 ≥ 4 goals:** goals do not rise with speed. Faster defenders get back to goal sooner while the dribble stays at contact speed (`max_vx` 0.3 with the other fast knobs scored 3.4). A guard in position leaves 0.125 m on each side of a 0.18 m ball. Weakening the goalie or a wider goal (`--field goal_width=0.8`) are the levers, not brain speed.
- **Tried with no gain (20–24 matches each):** role hysteresis 0.3–0.7; a symmetric role hand-off (fewer robots attacking at once also meant fewer goals: scrambles create the chances); aiming at the side away from the goalie; slowing near the opponent; changing `k_curve`, `push_ahead`, `clear_depth`, `goalie_dist`.

**Not modelled:** the robot slowing or falling while pushing a heavy ball (the study saw 0.75 → 0.25 m/s and falls of 1/3 at 0.6), and robot–robot impacts at a 0.84 m/s closing speed. Floor-test both before using the preset in a match.

### Solo roles, interception, return to goal (2026-11-23)

For the "Switch" stage: one robot against a human. All knobs are in `brain.DEFAULTS`; `params.json` is unchanged. Turning `solo_roles`, `intercept_max_s`, `return_detour`, `return_block` and `return_back_vx` all to 0 reproduces the previous brain exactly (core sim_eval rows checked against HEAD).

- **Solo roles** (`solo_roles` 1, `solo_hold_s` 1.0): in auto mode with no opponent seen, the robot defends while the ball threatens its goal. A threat is either:
  - moving toward goal faster than `solo_def_vmin` (0.15 m/s), reaching the goal line within `solo_def_horizon_s` (3 s) and crossing within `solo_def_margin` (0.3 m) of the mouth; or
  - moving (not away from goal) inside our `solo_third`.

  Otherwise it attacks. To stay defending, a slower ball (half of `solo_def_vmin`) is enough. `solo_zone` (off) makes a defender leave its goal only for a ball in its home zone.
- **Ball model** `ball_decel` (0.45 m/s², same as the sim): straight line with constant deceleration. `_arrival` gives the time and y where the ball crosses a line; `_ball_at` gives its position at a time. Measure the real ball's value on the floor.
- **Interception** (`intercept_max_s` 2, `intercept_vmin` 0.15, `intercept_near_m` 0.4): for a moving ball, the attacker aims where the ball will be when it arrives (fixed point of `_cost`). It is skipped while pushing or within 0.4 m of the ball: chasing a dribbled ball's predicted position broke the push (moving-ball goals at 0.7 s lag went 29 → 15 of 40 before this gate).
- **Return to goal:**
  - Not slowed to contact speed.
  - `return_detour` steps around a ball that is not coming at goal. It is skipped for incoming balls because touching those is a save; with the detour applied to them, goalie saves fell 88 → 82%.
  - `return_back_vx` 0.25: while turning round, the robot backs toward its goal. Time until it moves toward goal: 1.57 → 0.90 s.
  - `return_block`: if the guard line cannot be reached before the ball, step into the ball's path. It rarely fires (about 1.5 s per 12 min), because human shots pass the robot within about 0.5 s.
- **Sim:** `kick`, `shoot`, `aim`, `schedule` (scripted human) and scenarios `return` and `rolling_ball` (also usable from the UI scenario box).
- **sim_eval:**
  - new row groups `human`, `return`, `moving`;
  - `--scen` picks row groups;
  - `--lag L ...` adds a column per total lag (camera L/2 + walker L/2, `act_lag_s` L/2);
  - `human_solo` honours `role_mode` (defend = keeper reference).

Results, fast-play, errors ON. Columns: before / after at 0.3 s total lag, then before / after at 0.7 s. Runs: 60 seeds; human = 10 × 3 min.

| | 0.3 before | 0.3 after | 0.7 before | 0.7 after |
|---|---|---|---|---|
| human: robot goals / conceded per 3 min | 1.5 / 11.9 | 1.9 / 10.9 | 0.9 / 10.9 | 0.8 / 10.6 |
| human: saves of shots | 28% | 34% | 34% | 36% |
| human: right role, shots / rolls | 0 / 100% | 98 / 98% | 0 / 100% | 96 / 98% |
| human: shot → defend / → moving back (s) | – / 1.57 | 0.23 / 0.90 | – / 1.90 | 0.43 / 1.40 |
| human: role switches /min, fast wz rev /min | 0, 1.3 | 11.8, 2.2 | 0, 1.6 | 11.2, 2.3 |
| return: on line (s after shot), ball's flight (s) | 5.8, 2.2 | 5.4, 2.2 | 5.7, 2.2 | 5.5, 2.2 |
| return (auto): saves | 66% | 66% | 57% | 57% |
| moving: hit / toward goal / goal (of 60) | 60/58/59 | 60/59/58 | 58/56/40 | 59/53/46 |
| goalie saves; 1v1 fast wz rev /min | 87%; 1.9 | 87%; 1.7 | 72%; 2.6 | 72%; 2.1 |

**What this means for the Switch stage:**
- The rule picks the right role and reacts in time.
- It saves only about 35% of human shots. A pure keeper (`role_mode` defend) saves 77% and concedes 3.9 against 10.9 goals per 3 min.
- The reason: from upfield, getting back takes 5.4 s, but a shot reaches goal in 2.2 s. No speed knob fixes that. `return_vx` 0.75 reaches the line in 4.4 s but adds no saves (28–35%), so keep the preset's 0.45.
- Also tried: `solo_hold_s` 1.5 / 2.5 give 34 / 35% saves, 10.9 / 10.7 switches per min, and at 0.7 s lag robot goals of 0.9 → 0.3. Keep 1.0: the human's actions drive the switches, not the hold.
- `solo_zone` 0.6: 37% saves, 1.2 robot goals.

The scripted human is harsh (an action every 4–9 s from 1.5–2.3 m out). Interception is neutral in 1v1: 3.4 vs 3.7 goals per 3 min over 24 matches, within noise, with gait switches 12.6 → 14.9 per min.

### Weaknesses

- **Corner balls** can't be extracted by the brain (both robots push into the corner); the sim's referee nudges them.
- **Goalie is easy:** a 0.36 m body in a 0.61 m mouth.
- **Dropout bursts** cause brief `pose_stale` stops.
- **Contact is idealised:** circles, no spin.

### Floor-tuning priorities

1. Camera heading calibration (`step` test). Then `yaw_learn` only if the remaining bias is > 5°.
2. `max_vx`, `push_vx`, `k_turn`, `push_turn_scale` (speed versus wobble).
3. `act_lag_s` (match the measured lag).
4. `k_curve`, `push_lat_tol`, `behind_cone_deg`.
5. `role_hold_s`, `role_hyst_s`, `role_tau_s`.
6. `goalie_dist`, `clear_depth`.
7. `pose_stale_s`, `field_margin`.

### Athletic: planned approach, coast, fast-gait heading bias (2026-11-24)

Preset `config/presets/athletic.json` = fast-light + `plan` 1, `coast_s` 0.3, `fast_yaw_bias_deg` -8, `ball_decel` 0.18.
Each new knob at 0 gives fast-light's behaviour exactly (brain DEFAULTS document them).

- **Plan** (`plan`): picks the fastest path to a stage `plan_stage_m` behind the predicted intercept point on the
  ball→goal line: Dubins arcs at `plan_radius` or 0.6×, optionally after a spin on the spot, or turn–straight–turn,
  directly or via a tangent point beside the ball. Each planned left/right switch costs `plan_flip_s`. It is followed
  by pure pursuit (lookahead grows with speed, `plan_look_s`). Replans happen only when:
  - the intercept moves more than `plan_replan_m` (shrinks to 30% over the last metre);
  - the push direction turns more than `plan_replan_deg`;
  - the robot is more than `plan_dev_m` off the path;
  - the path is used up.

  Behind the ball on the line, a pure-pursuit line follower takes over and slides off lateral error. If no path fits,
  it falls back to the old approach. Planning costs ≤ 2 ms. The committed path (≤ 20 points) is in `dbg["plan"]` for
  the UI.
- **Coast** (`coast_s`): when the own pose is older than this but younger than `pose_stale_s`, the robot keeps the
  last command and slows toward `coast_vx`. It does not steer on a stale pose.
- **`fast_yaw_bias_deg`**: added to the heading while the executing command is fast. It should equal the step test's
  `heading_bias_deg` at speed (travel − tag). In the sim, −8 beats 0 and +8.
- **sim / sim_eval**: `sim_burst_s_max`, `sim_fast_dir_deg`; `--floor` = Nov 24 floor errors (0.1 s latency,
  0.3–1.5 s dropouts, fast gait ×0.83 walking 8° right, walker lag 0.2, ball decel 0.18). New rows: solo jitter
  (wz reversals, RMS, replans/min, coast share), athletic (mean speed, time to ball), and 1v1 wz RMS / replans.

`--floor`, 100 seeds, 6 × 3 min, errors ON (`python -m fc.sim_eval --seeds 100 --matches 6 --floor --preset fast-light athletic`):

| | fast-light | athletic |
|---|---|---|
| solo goals / median / p90 | 97% / 14.0 / 22.4 s | 98% / 14.5 / 28.0 s |
| solo wz rev / fast rev /min | 12.7 / 1.1 | **9.8 / 0.6** (−23% / −45%) |
| solo replans /min, time to ball | –, 5.1 s | 8.5, 4.9 s |
| moving ball: hit ≤ 6 s / toward / goal | 72 / 88 / 59 | **84 / 94** / 58 |
| human: right role on shots, saves | 43%, 34% | 91%, 39% (ball_decel 0.18) |
| 1v1 goals/3 min; wz rev / fast rev; replans | 3.7; 14.6 / 1.4; – | 4.5; 15.9 / 2.2; 20.6 |

Targets: goal rate held and jitter dropped. Wz reversals fell 23% at 100 seeds, against the ≥ 30% target; at 40 seeds
the drop was 31%. The solo median did **not** drop: it rose 0.5 s, and the tail is worse. Time to ball improved, so
the time is lost after first touch:
- dribbling is capped by `contact_vx` 0.3 (47% of solo time);
- corner and wall balls cost time.

Against the old 0.45 ball model, athletic was 14.0 vs 14.3 s with −33% reversals. In 1v1 the opponent keeps moving
the ball, which causes ~20 replans/min and more reversals.

**`ball_decel` matters:** with the floor ball (0.18), fast-light (0.45) predicts shots stop short and defends only 43%
of them. Set `ball_decel` from `ctl rollcal` in every preset.

**Floor A/B to run:** `fast-light` vs `athletic`, ×5 each. Log goals, time, and wz reversals from the run logs.

**Things that did not work:**
- A square-up latch (slower).
- Turning the line follower by the paced speed (35/40 goals).
- `plan_near_lat` 0.25/0.3.
- A shorter-stage push direction (own goals).
- `plan_wz` 2.1, `plan_radius` 0.4, `plan_look_s` 0.3/0.8.

### Dribble mode (2026-11-25, sim only)

`dribble: 1` (preset `config/presets/dribble.json`; fast-light unchanged). Built from the Nov 25 floor notes: predicting the meeting point and sprinting there worked; clunky turning near the ball and slow recovery after a sideways deflection did not. Second round of floor feedback: **no lateral offset** (6 cm and 3 cm both made the ball drift sideways) and **hit hard and straight** (a soft touch lets the slightly non-spherical ball curve away on the carpet).

- **Meeting point:** fixed point of "ball after our ETA" (ETA = onset scaled by how much we are already moving that way + distance at `dribble_gait_gain * max_vx` + half the turn), horizon `dribble_horizon_s` (3 s). Solved every tick from the ball's filtered velocity, also next to the ball. A velocity change > `dribble_cone_deg` or 0.3 m/s is a deflection: filters snap and the meeting point is re-solved.
- **Steering by geometry:** pure pursuit on the ball line (dead centre; `push_side_m` > 0 is still available); lookahead `dribble_look_m + dribble_look_s * v`; `wz = v * kappa`, v capped at `sqrt(dribble_alat / |kappa|)`. Far off the line the stage sits further back (1.2 x lateral offset) so the robot joins the line at a shallow angle. The orbit (`_route`) is kept for a robot in front of the ball.
- **Speed:** closing speed relative to the ball: `dribble_close` (0.55) at the touch, `dribble_margin` (0.65) 0.15 m out, braking-limited beyond; firm hits, then it keeps driving through. Jerk-limited ramp (`dribble_jerk`) that steps across the gait band.
- **Sim ball curve:** `sim_ball_curve` (rad/s at 1 m/s, redrawn at every touch/kick): heading rate = k / speed, so slow balls curve and fast ones go straight. `--floor25` sets 0.08 along with the Nov 25 ball decel 0.149, gait 0.88 and cap 0.8.
- Full knob list and superseded knobs: brain.py module doc. `python -m fc.sim_eval --floor25 --scen solo moving` prints touches/possession, gap in possession, wz near the ball and deflection re-touch.

100 seeds, `--floor25` (with ball curve), errors ON:

| | fast-light | dribble |
|---|---|---|
| solo goals ≤40 s / median / p90 | 98%, 13.1 s, 25.6 s | 93%, **8.5 s**, 23.2 s |
| mean speed, s to first touch | 0.25 m/s, 4.6 s | **0.35 m/s**, 4.2 s |
| touches/possession, mean gap in possession | 4.0, 0.04 m | 2.7, 0.10 m |
| near ball (<0.6 m): wz rms, reversals/min | **0.71, 12.8** | 1.05, 22.1 |
| deflections: re-touch ≤8 s, median | 86%, 2.2 s (136) | 85%, 3.6 s (68) |
| moving ball: hit ≤6 s, goal ≤15 s, median | 72, 54 of 100, 11.8 s | **96, 70 of 100, 7.5 s** |

Soft touches (close 0.15) under the same curve model: median 11.8 s, moving median 10.8 s. Speed sweep (first round, max_vx 0.75/0.9/1.0 at cap 0.8 vs 1.0) moved goal times < 1 s: no dribble-fast preset. Open: near-ball turning is busier than fast-light (lookahead 0.5 m + 0.5 s; longer is calmer but slower); 7/100 solo misses are mostly wall balls the sim referee had to free.

### Dribble v3 (2026-11-25, sim only)

`config/presets/dribble.json` is v3; `dribble-v2.json` keeps v2 for A/B (v3 misses the alignment target and recovers from deflections slower). New knobs default to 0 (v2 unchanged; tests check it); details in the brain.py module doc.

- **Where v2's near-ball reversals came from** (per-reversal context): 2/3 happened within 0.1 m of the ball, most > 0.2 m off the meeting-point line. The meeting point 1–3 s ahead swung the line under a carried ball, and pure pursuit then turned into the ball and shouldered it. Fixes:
  - `dribble_near_m` 0.15: at the ball, play the ball itself.
  - Line mode (`dribble_line_*`, `dribble_k_head`, `dribble_db_deg` 7, `dribble_k_vy` 3, `max_vy` 0.3): heading follows the push direction with a deadband, and vy slides off the lateral error. Off centre at the ball it keeps pace without closing in.
  - `dribble_commit_s` 0.3: a turn the other way waits 0.3 s unless it is big (> 0.8 rad/s).
- **Shot** (`dribble_shot_m` 1.0): latched when centred (4 cm) and lined up within 1 m of the goal. In the sim carrying already runs near top speed, so the gain is small (shot 0.50 → 0.58 m/s). The first version froze steering during the shot; walking drift then made the hit off-centre and sent the ball wide. Steering stays on.
- **`fast_yaw_bias_deg` −8** (STATUS: the fast gait walks ~8° right). This is worth ~1.5 s of median: v3 without it scores 97% at a 9.7 s median with 15° alignment. v2 with it reaches 8.1 s. Set it from the step test.
- **Goalie:** `goalie_vmax` 0.75, `k_goalie` 6, `return_vx` 0.75. `solo_reach` 1 switches to attack when the robot can stand behind a threatening ball ≥ 0.4 s before it arrives, so it meets the shot head-on and counters.
- **Tried, no gain (dropped):** a wz low-pass (τ 0.15–0.3 s: slower, same reversals), fading the line pull near the ball, a different stage distance (0.6–1.6 × lateral), a wider centring tolerance (worse), max_vx 0.8, dribble_close 0.7, dribble_alat 1.3.

`python -m fc.sim_eval --seeds 100 --matches 10 --floor25 --scen solo moving human goalie --preset fast-light dribble-v2 dribble`, errors ON:

| | fast-light | dribble v2 | dribble v3 |
|---|---|---|---|
| solo goals / median / p90 | 98%, 13.1, 25.6 s | 93%, 8.5, 23.2 s | **98%, 7.7, 17.9 s** |
| mean speed, s to first touch | 0.25, 4.6 | 0.35, 4.2 | 0.38, 4.1 |
| near ball: wz rms, reversals/min | 0.71, 12.8 | 1.05, 22.1 | 0.94, **12.1** |
| heading error at arrival, median / p90 | 26 / 118° | 19 / 66° | 19 / 77° (target 15: missed) |
| near ball: vy in use, shot speed at goal | 35%, 0.22 | 28%, 0.50 | 49%, 0.58 m/s |
| deflections: re-touch ≤ 8 s, median | 86%, 2.2 s | 85%, 3.6 s | 71%, 4.6 s (41 vs 68 deflections) |
| moving ball: hit / goal of 100, median | 72 / 54, 11.8 s | 96 / 70, 7.5 s | 96 / **83**, 7.3 s |
| goalie saves (defend) | 89% | 89% | **94%** |
| human: robot goals / conceded per 3 min, saves | 1.3 / 7.4, 55% | 2.6 / 8.4, 48% | **4.5 / 7.3, 55%** |
| human: defend → attack switches/min | 6.5 | 6.5 | 6.3 |
| 1v1: goals/3 min, traps | 5.3, 10 | 7.4, 16 | 8.5, 18 |

Alignment is the heading at the first touch of each possession against the direction from the ball to the goal centre. One in ten arrivals is a touch from the wrong side (~145°), and chase arrivals are 12–18° off. Medians at 100 seeds move about ±0.4 s between nearby settings. At 200 seeds the ranking holds: v3 98%, 8.2 s, 12.2 reversals/min; v2 94%, 8.7 s, 22.2.

### Contested play vs a human (2026-11-25, sim only)

Floor game vs a human, dribble v3: 0–3 in 3 min, 30.7 m walked, 66 wz reversals (22 fast), own tag lost 33 times (human
body over the robot). Preset `config/presets/vs-human.json` = dribble v3 + the knobs below (all default 0 = off; knob
docs in the brain.py module doc). Without opponent pressure (no foreign touch for `press_s` 8 s) solo play is v3.

- **Ball model** (`contest`): a ball whose velocity changed over ~0.2 s by more than `contest_dv` 0.3 m/s (or 0.25 m off
  the rolling prediction) on two frames, not a wall bounce (change along the wall normal) and not our push (change
  pointing away from us within 0.4 s of being at the ball), was touched by someone else: **contested** for 1 s. A ball
  back from > 0.3 s hidden far from the model's prediction also counts. Contested: alpha-beta smoothed ball, 0.5 s
  prediction horizon, no deflection snaps, and the target is committed while we are > 0.4 m from the ball. The goalie
  always tracks the raw ball (smoothing lag cost ~1 goal/3 min). Detection: about 2/3 of the human touches made while the ball is visible;
  1 false touch in 60 solo runs.
- **Occlusion:** own tag hidden → dead reckoning on the commands (×0.9 gain) at 0.6× speed up to 1.5 s, then stop (under
  pressure from 0.3 s; otherwise after `pose_stale_s`, so solo is v3). The preset sets the app's `stale_stop_s` 1.6, or
  the app stops the robot first (**a robot can walk blind for 1.6 s at reduced speed: watch this on the floor**). Ball
  hidden → frozen (contested) or rolled on (free) for up to 2 s; a defender holds the goal centre; beyond 2 s the robot
  guards the goal centre instead of standing still. `dbg.occluded`, `dbg.ball_state`.
- **Wide-mouth goalie** (`guard_line_m` 0.2; the real mouth is 1.22 m): on the line it slides instead of turning to walk
  to a guard point that moves along the mouth; 15° heading deadband with a latched sideways heading; returns aim at the
  mouth centre first; clear ↔ guard holds 0.8 s; defender turns use the 0.3 s turn commitment. These removed the extra
  fast reversals that defending added (guard/return/clear flip-flops were 2/3 of them).
- `gk_out` (narrow the angle by coming out on the ball–goal line): no gain (10.2 vs 10.4 against). Off.

**Hard role rules** (`hard_roles`, solo, under pressure; ball-only, no human tag; `dbg.rule`):

| state | condition (checked in order) | → |
|---|---|---|
| defending | less than `hr_hold_s` 2.5 s since the switch | defend (`def_hold`) |
| defending | ball in the opponent half (+0.1 m), no shot coming | attack (`opp_half`) |
| defending | ball free, < `hr_exit_v` 0.3 m/s, not coming at us, our ETA ≤ `hr_exit_eta` 2 s | attack (`free_reach`) |
| defending | otherwise | defend (`def_stay`) |
| attacking | shot predicted at the mouth (+`solo_def_margin`) within 3 s | defend (`shot`), or attack if free and we can stand behind it first (`meet_shot`, solo_reach) |
| attacking | ball within `hr_zone` 0.5 × length of our goal line and (contested or moving at us > `hr_vin` 0.1) | attack if within `hr_stick_m` 0.35 m of it and goal-side (`stick`), or free and reachable first / met head-on from goal-side (`reach`), or < `solo_hold_s` since the last switch (`att_hold`); else defend (`zone`) |
| attacking | otherwise | attack |

Defending clears a contested ball near goal only from goal-side (walking round it opened the goal).

**Results** (`--floor25`, errors ON, 80 × 3 min per column, ± = standard error; `sim_eval --scen vshuman` prints both
profiles; the human model is `sim_eval.HUMAN`, ball-only, with its body hiding the robot/ball for 0.5–2 s while close):

| | dribble v3 | vs-human | vs-human, hard_roles 0 |
|---|---|---|---|
| *dominant human* (not put off by robot touches): goals for / against | 0.9 / 17.0 ±0.3 | 0.7 / **15.8** ±0.2 | 0.8 / 17.9 |
| role switches /min | 21.8 | **18.3** | 23.0 |
| wz rev / fast rev /min | 16.0 / 2.4 | 19.0 / 3.9 | 16.6 / 2.6 |
| goal open s/3 min; stalled while hidden; app stale-stop s/3 min | 34; 37%; 17 | **30; 24%; 5** | 36; 34%; 6 |
| *dribbler human* (robot can win the ball): goals for / against | **6.2** ±0.4 / **9.2** ±0.2 | 3.7 / 10.4 | 5.4 / 9.8 |
| role switches /min; fast rev /min | 15.3; 2.4 | 15.1; 3.2 | 16.7; 2.6 |
| solo push ≤40 s / median / p90 (100 seeds) | 98%, 7.7, 17.9 s | 99%, 7.6, 20.7 s | |
| moving ball hit / goal; goalie saves sideways | 96 / 83; 94% | 96 / 81; 100% | |

What this says:
- **The commitment pays only against a human who wins the ball anyway** (like the floor game): −1.2 goals against
  (−7%), −16% role switches, less goal-open time. Against a human the robot can contest, pressing beats keeping:
  the rules cost 1.7–2.5 goals for and concede ~1 more. In the sim the human dribbles in and scores from close range
  past a keeper on a 1.22 m mouth (saving more needs a narrower goal, not a role rule). Floor A/B: vs-human vs
  vs-human with `hard_roles: 0`.
- **Item 1 (retargeting jank) is not shown by the sim:** the sim gives dribble v3 16–17 reversals/min, 2.4 fast;
  the floor game had 22 / 7. The contested model did not lower reversals in the sim (the sim human's ball rolls freely
  between touches, so predictions stay good). The remaining fast reversals sit in the defending phases, which the
  robot uses much more under the rules. Check on the floor with the run logs (`dbg.ball_state`, `dbg.rule`).
- **Occlusion:** no stalls from a lost ball (v3: ~8 s per match of `ball_lost_hold`), stale stops 17 → 5 s per 3 min,
  recovery median 0.17 → 0 s.

### Fences (2026-11-27, sim only)

Floor Nov 27: a corner ball, the robot routed round it to get behind, walked into the fence and tipped (fallen
cutoff 137 deg). Cause in code: targets were kept only `field_margin` 0.12 m inside the edge, less than the 0.18 m
body radius, and a wall ball's push direction was rotated just enough to put the stage point 0.12 m off the fence.

Knobs (brain.py doc, presets dribble + vs-human): `wall_margin_m` 0.28 clamps every target / stage / plan waypoint /
carrot into the field shrunk by 0.28 (goal mouth: to 5 cm short of the line) and guards the final command in every
role (speed toward a fence capped at what brakes at 0.8 m/s^2 before 0.18 m after act_lag_s; inside the margin a
push away, up to 0.2 m/s). `wall_ball_m` 0.32: a ball on a side fence is banked (push aimed at the goal mirrored
through the fence, steepened until the contact point keeps the margin; the ball comes off the fence toward goal).

Geometry limit (not a bug): with the robot centre >= 0.28 m off both fences and contact distance 0.27 m, a ball
pressed into a corner cannot be pushed out at all (every contact pushes it into both fences). The robot stays
clear; the 6 s referee nudge (sim) or a person frees it. That is why traps go up.

Sim: `wall_balls` scenario (ball against a fence 75% / in a corner 25%, robot in the open), fence contact = body
(0.16 m) touching a side fence or an end fence outside the mouth, would-tip = touching it > 0.15 m/s or 4 cm deep.
`--floor25 --seeds 100 --preset dribble --scen wall solo --field length=3.36 width=2.70`:

| | v3 (fence off) | margin only | margin + bank (preset) |
|---|---|---|---|
| wall balls: goals <=40 s, median s | 63/73, 17.0 | 70/73, 18.7 | 67/73, 19.6 |
| corner balls: goals, median s | 25/27, 13.7 | 27/27, 16.4 | 25/27, 16.2 |
| fence contacts / would-tip / referee traps | 252 / 228 / 60 | 14 / 7 / 95 | 6 / 2 / 87 |
| runs with a tip | 90/100 | 6/100 | 2/100 |
| open solo (attack_solo): goals, median s | 96/100, 9.3 | 98/100, 10.2 | 98/100, 10.0 |

Goals from wall balls lean on referee nudges in every column. Open-field solo is within noise on goals, ~0.7 s
slower median (attack_solo balls start up to 0.25 m from a fence, so some are wall balls). Not floor-tested.

### Demo round: keeper, long shot, speed, constant motion (2026-11-27, sim only)

Owner floor feedback (fenced 3.36 x 2.70 m): keeper should look alive; no stop-and-go (floor mean ~0.3 m/s); faster;
look smart (long shots). New knobs default 0 (brain.py module doc, "Demo round"); tests cover them.

- **Keeper (`gk_track`, in dribble + vs-human)**: middle of the mouth on the guard line, +-6 cm shuffle at 0.7 Hz (0.4 Hz since Nov 30)
  (feed-forward, sideways body = forward/back walking, the gait's best axis), shifted toward the ball's y / predicted
  crossing with a weight 0 at 2.2 m -> 1 at 1.0 m from the goal centre, or time-to-line 2.5 -> 0.8 s; clamp mouth
  less 0.15 m. Ball-only. vs-human release rules unchanged. Facing style (vy) saves less (94 vs 100%): not used.
- **Long shot (`shot_follow_s` 1.8)**: in line mode, a touch at fast-gait speed 0.4-1.0 m from the goal line whose
  contact line and heading both point inside the mouth, with no opponent in the lane, is the shot: drive through
  0.25 s, half turn toward the field centre, play on (max one per 3 s; the first version without the lane/cooldown
  check looped against a keeper: 1v1 deadlocks 4 -> 165). Solo: 54 of 98 goals are long shots that go in untouched;
  release median ~0.6 m out (the line-mode conditions are met late), goal rate/median unchanged.
- **`wall_post`**: deep in a mouth the end fence beside the post is a side wall (tips came from sliding sideways out
  of the mouth band into it). Applies only within robot_radius + 2 cm of the goal line (at the guard line it boxed
  the keeper in).
- **Speed (`dribble-fast`)**: max_vx 0.9 under walker cap 1.0 (`_stack.speed_cap`; sim_eval maps it to the sim clip
  under `--floor25`), wall_brake 0.5. max_vx 1.0 was faster (8.4-8.8 s) but 92-94% goals and more fence tips.
- **Constant motion: not achieved by small knobs.** Per downshift in solo (~15/min): off-centre at the ball (the robot
  stops and side-steps, ~9/min), spins with the ball behind/close, fence braking, pose dropouts. `cruise_v` 0.62
  (fast-gait floor, spins -> full-speed arcs) cut stopped time 12 -> 9-10% but cost 1.3-5 s of median and goals
  (95-89%); without arcs it changes nothing; `gait_down_v` (gait hysteresis) and accepting off-centre hits that
  still go in (removed) changed nothing. Left off. The real lever is fewer off-centre arrivals (ball control).

`python -m fc.sim_eval --floor25 --seeds 100 --matches 20 --scen solo goalie vshuman wall --field length=3.36 width=2.70`:

| | dribble before | dribble | vs-human before | vs-human | dribble-fast |
|---|---|---|---|---|---|
| solo goals, median s | 98%, 10.2 | 98%, 10.2 | 98%, 10.0 | 97%, 10.1 | 99%, 9.7 |
| mean speed m/s, stopped %, gait switches /min | 0.38, 12%, 32.5 | 0.38, 12%, 31.6 | 0.40, 11%, 33.6 | 0.39, 11%, 33.4 | 0.41, 13%, 29.8 |
| near-ball wz reversals /min | 12.6 | 13.3 | 13.1 | 13.6 | 12.4 |
| keeper (defend) saves, lateral err med | 94%, 0.10 | 94%, 0.10 | 100%, 0.10 | 100%, 0.10 | 94%, 0.10 |
| vsH dribbler: against /3min, shots saved, keeper err | 3.9, 59%, 0.31 | 4.2, 53%, 0.29 | 6.2, 58%, 0.29 | 4.9, 72%, 0.27 | 3.4, 68%, 0.24 |
| vsH dominant: against /3min, shots saved, keeper err | 11.3, 59%, 0.27 | 9.9, 49%, 0.27 | 11.2, 56%, 0.23 | 10.1, 58%, 0.25 | 10.2, 59%, 0.24 |
| wall balls: fence contacts / tips | 6 / 2 | 4 / 0 | 10 / 5 | 8 / 3 | 2 / 1 |

Shots = the modelled human's shots (most goals against are dribbled in); keeper err = |robot y - ball y| when the
ball reaches the robot (defend role at the shot). vs-human counts at 20 x 3 min swing by ~+-0.5 goals and 1v1
deadlock counts by 5-40 between nearby settings (chaotic): judge on goals against. Floor checks: dribble-fast 2 s
bursts/arcs at 0.9 first; watch the keeper shuffle and the follow-through near the fence.


### 1v1 Coach (2026-11-27, sim only)

Design: [1v1-design.md](1v1-design.md). `brain.Coach(brains, field).update(world, params)` once per tick returns
per-call params for each brain (`coach_task` attack / challenge / jockey / goalie / recover, `coach_why`,
`coach_adv`, `coach_poss`, `coach_aim_y`); `sim_eval._loop` runs it when `coach` is set. Preset `match.json` = dribble
+ `coach` 1, `aggression` 0.75. No coach / no `coach_task` = the brain as before (test). Play screen fields: `dbg.task`,
`dbg.intent` (reason text), `dbg.adv`, `dbg.possession`, `dbg.shadow` = [ball, J] while shadowing. (The app loop runs it since the Nov 27 simplification.)

**Deadlock jump 6 -> 64 (vs-human 1v1, 20 x 3 min, 6c3f8ee):** not the hard roles (they are solo-only) and not two
robots near the ball. One attacker deep in its own goal mouth with the ball beside its post: the new `wall_post`
side wall's push-away (0.08 m/s) cancelled the dribble ramp's first step (0.04 m/s per tick from a standstill), so
the robot stood still for minutes; the sim referee only frees balls a robot touches. Ablation: `wall_post` 0 -> 3,
`gk_track` 0 -> 27, `shot_follow_s` 0 -> 33. Fix: the post wall only caps speed (no push-away): vs-human 64 -> 11
deadlocks, goals 2.4 -> 3.7; dribble 12 -> 11. The remaining ones are an attacker orbiting a ball 0.5 m off its own
end fence (pre-existing, `dr_route`).

What was added beyond the design, and why:
- **Aim away from the shadow** (`coach_aim_y`): the ball player aims at the side of the mouth whose line passes the
  opponent widest. A shadow on the ball-goal line otherwise sits in the dribble path. +0.6 goals/3 min.
- **`aggression` = how close the ball player may come to the shadow** (opponent guard: stop 0.45 - 0.09a m, walking
  pace 0.3a m/s allowed at that distance; also the opening threshold 0.8 - 0.6a s). A stricter guard on the
  ball player halves goals: a keeper on the line can only be beaten by passing close to it. The shadow's guard
  stays 0.45 m / 0. Shorter `jockey_m` did not add goals (0.5 m: 1.9; 1.0 m: 2.6; keeper only: 0.5).
- Dashes (challenge) almost never fire: a loose ball goes to whoever is "first" anyway, and an owner's ETA is
  always < 0.35 s below the shadow's (0.75 m away, 0.4 s onset).

`python -m fc.sim_eval --floor25 --matches 24 --scen goalie --preset dribble match --field length=3.36 width=2.70`
runs the rows below; the sweep used 96 x 3 min per column (same seeds):

| | dribble (no coach) | match a=0 | a=0.5 | **a=0.75** | a=1 |
|---|---|---|---|---|---|
| goals /3 min (90 s games >= 2 goals) | 3.75 (49%) | 2.47 | 3.86 | **4.01** (59%) | 4.56 (62%) |
| bumps /min; closing mean; share > 0.3 m/s | 6.1; 0.51; 72% | 1.2; 0.18; 18% | 3.5; 0.18; 12% | 4.1; 0.22; 19% | 4.4; 0.25; 30% |
| both robots < 0.5 m of the ball | 26% | 29% | 24% | 22% | 21% |
| possession changes /min | 4.6 | 5.5 | 5.4 | 5.6 | 5.8 |
| other robot goal-side in opp. possession | 58% | 67% | 60% | 58% | 56% |
| deadlocks / referee traps (96 matches) | 22 / 505 | 29 / 555 | 36 / 561 | 36 / 584 | 21 / 553 |
| mean speed m/s; wz rev / fast /min | 0.29; 13.9 / 1.5 | 0.22; 15.1 / 2.1 | 0.23; 15.0 / 2.1 | 0.23; 15.4 / 2.2 | 0.24; 15.3 / 2.2 |
| task changes /robot-min; role flips | -; 5.1 | 15.3; 10.8 | 15.2; 10.3 | 15.3; 10.3 | 15.2; 10.5 |

Possession and goal-side are measured from sim truth with the coach's rule, for both columns. Missed design
targets: bumps <= 1/min (only at a=0, at the cost of goals), both near the ball <= 10%, goal-side >= 70%, task
changes <= 8. **The biggest goal lever is not the coach:** ~5.8 referee traps per 3 min (corner balls with one
attacker: the fence-margin geometry limit, see Fences) cost >= 35 s of play; on the floor nobody nudges them.
Floor check before a 2-robot game: a=0.75 means touches at walking pace between the ball player and the shadow.

### Keeper lateral lag (2026-11-27, Nov 27 floor log + sim)

Floor (`runs/20261128T071036Z-goalie`, play, max_vx 1.0): ball age 0.15 s (camera + eye; position is led by it);
ballvel turns a shot into the right crossing in 0-2 frames; the guard target follows the crossing the same tick.
The lag is the walk: on the line the keeper slides by forward/back walking, and **backward is clipped by the walker
at 0.3** (-0.25..-0.75 commanded all walked 0.20-0.25 m/s; forward 0.75 walked ~0.5); 21% of guard ticks commanded
< -0.3. The accel_vx 1.2 ramp took 0.5 s to the fast gait (0.6), then ~0.1-0.15 s walker lag. Conceded #3 needed
0.45 m backward in 0.68 s; #6 started moving 0.6 s after the shot. The robot was seen through every on-target shot
(blind stops were not a cause). Changes (TUNE): `max_vx_back` 0.3 (shape: the ramp state matches the walker, no
phantom -0.75 to unwind on a reversal) and `gk_accel_vx` 2.5 (guard phase only: accel and braking).
Sim, `--floor25 --preset play --set max_vx=1.0 wall_brake=0.5`, 24 x 3 min, same seeds, before -> after: human
saves 58 -> 65%, conceded 7.0 -> 5.8 /3 min; vsH conceded dribbler 7.1 -> 6.8, dominant 14.3 -> 12.9; goalie 30/30,
lat err 0.10 -> 0.09; return 23/29 both; solo 29/30 6.4 s both; 1v1 4.0 -> 3.9 goals (13 deadlocks: one match, an
anti-ram standoff; 48 matches: one deadlocked match each). Floor-like gallery (scratch: sideways dribble, 40% hidden
before the shot, 30% redirected, 0.8-1.8 m/s, 1200 paired shots): 88.3 -> 90.7% (55 better / 27 worse). Not
cheap: the backward speed itself (walker `max_vx_backward`, fc/robot) and turning to face the threatened side.

### Keeper look-ahead (2026-11-27, Nov 27 floor logs + sim)

Floor (`runs/20261128T071036Z-goalie`, `runs/20261128T072833Z-goalie`, 37 shots; ball moving >= 0.3 m/s toward
goal inside shot windows): ball position error of the rolling model after h s, median / p90: 0.25 s 3 / 25 cm,
0.5 s 11 / 63, 0.75 s 21 / 66, 1.0 s 33 / 75 (constant velocity: 39 cm at 1 s). Guard-line crossing y error by time
left to the crossing: < 0.25 s 1 / 6 cm, 0.25-0.5 s 2 / 21, 0.5-1.0 s 10 / 53, 1-1.5 s 19 cm (n 7). The p90 tail is
deflections, redirects and shots taken while the human hides the ball, which no model predicts. The guard target
was within 10 cm of the real crossing <= 0.1 s after the shot in 8 of 11 tracked crossings (one shot was hidden for
0.4 s). The conceded shots: keeper near the middle at the shot (|y| <= 0.05), crossing 0.40-0.48 m out, walked
0.08-0.3 m before the ball arrived. **The horizon is not the limit; the walk is** (backward ~0.25 m/s, forward
~0.5), and nothing before the shot tells which corner a human picks from the middle.

Sim, `--floor25 --preset play --set max_vx=1.0 wall_brake=0.5`; floor-like gallery (scratch, as above; also on the
floor field 3.38 x 2.65 and with corner-only shots |y| >= 0.3), 1200 paired shots each. Tried and dropped (no gain):
lead the distance weight and aim with the ball's position 0.5-2 s ahead (-0.2..-0.5 pts); aim at the rest point of a
ball that stops short (gallery +-0; 1v1 goals 3.9 -> 4.9, both keepers worse); commit fully to the crossing once the
keeper's own travel time + 0.3-0.5 s exceeds the ball's (no change: shots already reach w = 1 in time; human row
60% = 60% at 72 matches); hold the middle of the shot cone when far (-0.4 pts). Attacker heading: the human is not
tracked, only the ball.

Kept: **`gk_asym_m` 0.15** (TUNE). Before a shot the guard point sits 0.15 * (1 - w)^2 * sin(yaw) m toward the
keeper's backward side, so the slow (backward) and fast (forward) walks reach their posts in about the same time;
also while the ball is hidden. Gallery before -> after: 90.7 -> 92.3% (43 better / 23 worse); floor field 96.2 ->
97.2% (28 / 15); corner shots 83.4 -> 86.5% (74 / 37); corner shots on the floor field 91.2 -> 94.2% (59 / 23).
Human rows at 72 x 3 min: saves 60 -> 60%, conceded 6.4 -> 6.3; vsH dribbler conceded 7.0 -> 7.5, dominant 13.8 ->
13.1 (noise level ~0.4). 24 x 3 min: goalie 30/30, lat err 0.09 both; solo 29 -> 30/30; 1v1 3.9 -> 4.0 goals, 13
deadlocks both; return 23/29 both. Floor check: before a shot the keeper stands ~0.13 m off centre toward its back.

### Show 1v1: where the 90 s go, and what raises goals (2026-11-28, sim only)

Method (scratch harness, not in the repo): the real `App("sim")` with preset `play`, show flow (kickoff 25 %, 3-2-1,
spin celebration, kickoff restart) ticked headless on a fake clock; 300 games per row, same seeds. It reproduces the
Nov 28 rehearsal (first 25 seeds: 1.08 goals, 7/25 >= 2). Two models: **app** = field.json 2.68 x 2.19 with the app's
sim errors (ball decel 0.45); **floor** = 3.38 x 2.62 (Nov 27 camera field) + FLOOR25-like errors (fast gait 0.77 at
1.0, ball decel 0.149, latency 0.07, -8 deg veer). Run-to-run noise ~0.03 goals; SE of a row ~0.07.

**Show overhead does not cost goals**: the match clock runs only in play. Per game, wall time = 90 s play + kickoff
walk 16-19 s + countdowns 7-8 s + celebration ~5 s (~118-122 s). **Play time (base)**: ball in a corner 26 s (both
models), on a side fence 20 s, both robots within 0.5 m of it 17-22 s, open play 21-28 s; first touch 1.1-1.6 s after
each 3-2-1. Corner episodes: 3.8 per game, 80 % at the attacked end; the ball rolls along the side fence (1.5 s before:
|y| ~0.95, |x| ~0.7) with the attacker chasing/carrying (`dr_carry` 22 s of the 26), the other robot on its line.
With `wall_margin_m` 0.28 a cornered ball can only be pushed into the corner (see Fences), so 3.3 of 3.8 episodes end
only by the sim referee (6 s rule).

| row (300 games) | app: goals, >= 2 | floor: goals, >= 2 | bumps / hard (> 0.3 m/s) per game, app; floor |
|---|---|---|---|
| base (`play`, trap 6 s) | 1.33, 38 % | 1.56, 53 % | 7.0 / 0.39; 5.3 / 0.41 |
| referee frees a wedged ball after 3 s (0.35 m nudge) | 1.59, 49 % | 1.93, 60 % | 7.9 / 0.58; 6.1 / 0.46 |
| ... and re-spots it at the centre | 1.85, 58 % | 1.90, 61 % | 4.8 / 0.64; 2.6 / 0.27 |
| ... centre + `max_vx` 1.2 | 2.13, 67 % | 2.01, 64 % | 4.8 / 0.73; 2.9 / 0.45 |
| `max_vx` 1.2 alone | 1.39, 37 % | 1.75, 58 % | 7.0 / 0.46; 5.5 / 0.43 |

Closing max is 0.6-0.85 m/s in every row (a 300-game tail). Trap rule 1 s is worse than 3 s (app 1.51, floor 1.68:
early nudges break up balls about to be played); 2 s ~ 3 s. No gain (within noise, or worse in one model):
`aggression` 1.0 (app 1.18, floor 1.72, hard bumps 0.8 / 0.7), `wall_margin_m` 0.22, `kickoff_x_frac` 0.2 / 0.33,
`wall_ball_m` 0 / 0.2 / 0.45 (0.45: 0.95), `dribble_shot_m` 1.5, `dribble_close` 0.8, `goalie_dist` 0.5,
`goalie_vmax` 0.4, Coach aim toward the centre. `jockey_m` 1.2: floor +0.3 but app 0.96, and worse with only the
field or only the errors changed: not robust.

### Keeper fall: sideways + turn on guard entry, harsh shuffle reversals (2026-11-30, floor log + sim)

Floor (`runs/20261130T223601Z-match`, first 2-robot match, field 2.30 x 1.40): red rolled over sideways in guard
(tilt > 25 deg from ~76.2 s, 121 deg at 76.7 s). Every guard tick with |vy| >= 0.2 and |wz| >= 0.3 came in the first
second after guard took over (from `jockey` at 61.1 and 75.4 s, from `dr_chase` at 73.2 s) with the body 20-75 deg off
its sideways heading and 4-28 cm off the line in depth. Guard drives all three axes at once: depth error x `k_goalie`
6 is body vy (saturates at 5 cm), heading error is wz, the mouth target is vx. Before the fall: vy -0.3 + wz -0.4..-0.66
+ vx +0.15..0.39 for 0.8 s, then (tag hidden 0.3-0.9 s, dead-reckoned) vx swung +0.39 -> -0.3 in 0.33 s at
`gk_accel_vx` 2.5. accel_vy 0.5 also kept vy saturated after the depth error was gone. Red 39 vx reversals/min (blue
17): red was keeper 27 % of play and the +-6 cm shuffle at 0.7 Hz reverses vx ~80 times per guard-minute.

Changes (TUNE): **`vy_wz_full` 1.0** (shape, every command: |vy| <= max_vy (1 - |wz| / 1.0), from the shaped wz; vy
gives way at once, so the keeper turns first, then strafes), **`gk_accel_vx` 2.5 -> 2.2**, **`gk_shuffle_hz` 0.7 -> 0.4**.
Metrics: combo = ticks with |vy| >= 0.2 and |wz| >= 0.3; harsh = vx sign change with a > 0.4 m/s swing within 0.25 s.

Gallery (as above, 4000 paired shots; base / floor field / corner shots), `vy_wz_full` 1.0 in all rows but the first:

| row | saves | guard combo | vx rev / guard-min | harsh / guard-min |
|---|---|---|---|---|
| before (2.5, 0.7 Hz, no vy cap) | 91.8 / 96.7 / 86.2 % | 2.7 % | 58.2 | 30.5 |
| gk_accel_vx 1.2 (no boost) | 88.8 / 94.6 / 82.7 | 0.2 | 46.3 | 13.0 |
| 1.6 | 89.7 / 95.4 / 84.0 | 0.2 | 50.9 | 20.4 |
| 1.8 | 90.3 / 95.4 / 84.5 | 0.2 | 52.3 | 24.5 |
| 2.0 | 90.5 / 95.5 / 84.3 | 0.2 | 54.3 | 25.9 |
| 2.2 | 90.6 / 96.0 / 85.0 | 0.2 | 55.7 | 28.2 |
| 2.5 | 91.8 / 96.7 / 86.2 | 0.2 | 58.2 | 30.6 |
| **2.2 + shuffle 0.4 Hz (kept)** | 91.2 / 96.5 / 85.5 | 0.2 | 50.3 | 24.1 |
| 2.5 + shuffle 0.4 Hz | 92.0 / - / 86.0 | 0.2 | 53.3 | 26.5 |

The vy cap costs no saves (the gallery keeper starts on its heading). 1.6-2.0 are flat; the benefit comes between 2.0
and 2.5, half from accel and half from braking (2.0 accel + 2.5 braking 90.8 %, 2.5 + 2.0 braking 90.6 %). The shuffle
at 0.4 Hz is free (saves +-0) and cuts reversals: 2.2 + 0.4 Hz keeps ~80-90 % of the 1.2 -> 2.5 save gain with 21 %
fewer harsh reversals than before. Show 1v1 (300 games, app field / Nov 30 field 2.30 x 1.40): goals 1.34 -> 1.28 /
1.22 -> 1.34 (noise ~0.07-0.1); combo 5.4 -> 0.3 % / 5.8 -> 0.4 % of ticks (guard 10.8 -> 0.9 % on the small field,
floor red 9.9 %); harsh guard reversals 6.7 -> 5.1 / 50 -> 33 per guard-minute. `vy_wz_full` 1.5 leaves 1.9 % combo
(dribble chase, jockey). The sim has no tipping, so whether this stops the fall is a floor question. Floor check: red
in goal, Coach jockey -> goalie switches (it should turn to sideways before sliding sideways), shuffle reads as alive
at 0.4 Hz, keeper saves vs the Nov 27 78 %. Teleop strafe + turn is capped too (same shaper).

### Softer shaping after the Nov 30 falls (2026-11-30 evening, sim only)

Floor (Nov 30 session, same shaping as Nov 27: accel_vx 1.2, decel_vx 2.0, accel_wz 4, decel_wz 2, max_wz 2): tilt
> 20 deg while moving 0.1 % (Nov 27) -> 2.5 % of samples. Every fall / near-fall came in a fast yaw swing near the
4 rad/s^2 limit, often with a speed change (red keeper vx +0.39 -> -0.30 after wz +1.0 -> -0.65; blue after a kickoff
sprint to 0.8 m/s while wz ramped -0.8 -> +1.63 on a 1-s-old pose; blue braking 0.72 -> 0 in 0.4 s at wz -1.46; other
25-35 deg tilts at 0.6-1.5 rad/s and 0.6-0.97 m/s). Tilt > 20 deg in 5.3 % of samples at |dvx/dt| > 2.1 vs 1.7 % < 1.3.

Changes: `play` max_wz 2 -> 1.2, accel_wz 4 -> 1.5, decel_wz 2 -> 1.5, accel_vx 1.2 -> 0.8, decel_vx 2 -> 1.2 (max_vx 0.8,
the owner's). TUNE: **`max_alat` 0.4** (shape: |vx wz| <= 0.4 m/s^2; the vx target shrinks to 0.4 / |wz| and ramps at
decel_vx while wz is held to 0.4 / |vx|, so a turn at speed slows first; the dribble plans its curve speed with
min(dribble_alat, max_alat)), **`pose_turn_s` 0.3** (own pose older than 0.3 s: wz decays to 0 at decel_wz, vx and vy
only hold or shrink), brain-made zeros ramp (`shape(ramp_stop=True)`; app stops still pass at once; superseded Dec 1 night: no
`ramp_stop`, every zero ramps except the app's instant stops), `gk_accel_vx`
2.2 -> 1.2, `goalie_vmax` 0.75 -> 0.45 (guard stays in the slow gait: keeper gait-band steps 18 -> 3 /min).

Events per robot-minute of play (onsets): dwz = |dwz/dt| > 2 rad/s^2, alat = |vx wz| > 0.4 m/s^2, dvx = |dvx/dt| >
1.3 m/s^2 (gait-band steps 0.45 <-> 0.6 counted apart: they are deliberate one-tick jumps). Show 1v1 = real App, show
flow, 300 games x 90 s (app field / Nov 30 field 2.30 x 1.40); gallery = floor-like keeper shots (4000 / floor field
2000); turn = attack, ball 0.9 m straight behind, time to face it within 10 deg; sim_eval `--floor25 --preset play
--set max_vx=0.8`, 24 x 3 min.

| | before | values only | + max_alat 0.4 (dribble 1.0) | **final** |
|---|---|---|---|---|
| show: goals / game, app; Nov 30 field | 1.26; 0.98 | 1.19; 1.19 | 0.92; 0.82 | **1.09; 1.02** |
| show: dwz / alat / dvx events per min (app) | 108 / 9.2 / 133 | 0 / 4.2 / 0 | 0 / 0.03 / 0 | **0 / 0.27 / 0** |
| show: ticks with vx wz > 0.4 | 4.8 % | 2.9 % | 0.0 % | **0.0 %** |
| show: gait-band steps /min | 17.3 | 16.9 | 14.2 | 14.4 |
| gallery saves (floor field) | 91.2 (96.7) % | 86.9 (93.5) | 85.8 (92.3) | **85.1 (91.0)** |
| gallery: dvx events /min; harsh vx reversals /guard-min | 235; 24 | 0; 0 | 0; 0 | **0; 0** |
| turn 180 to the ball | 2.22 s | 3.12 | 3.44 | **3.61** |
| sim_eval solo: goals <= 40 s, median | 95 %, 8.3 s | | | 97 %, 12.8 s |
| sim_eval 1v1 goals /3 min; human saves | 3.9; 60 % | | | 3.8; 57 % |
| sim_eval vsH dribbler / dominant conceded /3 min | 6.5 / 14.4 | | | 9.8 / 15.5 |
| sim_eval moving: goal <= 15 s | 57 | | | 50 |

Also tried: `max_alat` 0.5 (+ dribble 0.5): show 1.21 goals but 1.6 % of ticks at 0.4-0.5; 0.6: 1.08 / 1.01. `gk_accel_vx`
1.6: saves 88.2 % but 190 dvx events /min (each guard step above 1.3). `pose_turn_s` 0: saves +1 pt, goals within noise.
`goalie_vmax` 0.75 is worse vs the dribbler (11.1 conceded). The softer values cost the vs-human keeper most (the
dribbler row), and the cap is what costs goals unless the dribble plans for it. Not changed: the gait-band step (14 /min,
a one-tick 0.15 m/s jump the walker needs to change gait) and the app's hard stops (goal, stale, flow stop). The sim has
no tipping: whether this stops the falls is a floor question. **Floor check: 10 min of 1v1, 0 falls, tilt > 20 deg
under 0.5 % of moving samples**; watch wide turns near fences, the keeper (slower to the corners), kickoff sprints.

### Goalie scoring, keeper position, clear limits, stuck fence balls (2026-11-30 night, floor replays + sim)

Goalie test scoring (`app.ShotCounter`, video-checked on the Nov 27/29 runs): a goal is a tracked crossing (fixes either
side of the line <= 1 s apart, interpolated crossing inside the mouth + 0.1 m, ball >= 0.15 m out within 1.5 s); a ball
seen again after > 1 s unseen starts a new track; shots only from in front of the line. Logged -> replayed
(conceded / saved / missed / shots): `20261129T064739Z` 2/10/4/16 -> 1/10/3/14 (post-resting ball dropped);
`…065006Z` 4/6/5/16 -> 4/4/3/12 (chip counted, net-retrieved ball dropped, two "saves" were balls rolled out of the
net); `20261128T072833Z` 4/14/3/22 -> 5/11/2/18 (two corner goals the camera put 5-8 cm outside the post).

Sim (play shaping unchanged). Gallery = floor-like keeper shots (base 3000, close = dribble within ~1 m 3000, floor field
2000); show = real App, show flow, 300 games, app field / 3.67 x 2.47, sim referee (6 s, robot at the ball) or a 3-s
push-off referee (any robot); fence + corner = s per game of play with the ball within 0.3 / 0.35 m of a fence.

| | before | keeper + clear | + `wall_giveup_s` 2 |
|---|---|---|---|
| gallery saves base / close / floor | 84.7 / 81.3 / 91.0 % | 88.9 / 91.2 / 90.8 % | (same) |
| show goals, sim referee | 1.02 / 0.99 | 0.96 / 0.90 | 2.01 / 1.83 |
| show goals, 3-s referee | 1.23 / 1.02 | 1.20 / 1.05 | 1.34 / 1.08 |
| fence + corner s, 3-s referee | 34.5 / 31.1 | 34.9 / 31.1 | 30.9 / 29.5 |
| would-tip fence touches /game, 3-s ref | 0.7 / 0.5 | 0.6 / 0.4 | 0.4 / 0.3 |
| hard bumps /game, 3-s ref | 0.39 / 0.39 | 0.40 / 0.37 | 0.48 / 0.45 |
| dwz / dvx events, vx wz > 0.4 /min | 0 / 0 / 0.35-0.48 | same | same |

Keeper: guard y = ball y x max(`gk_line_min` 0.6, guard depth / ball depth). The pure ball-goal-centre line point
(min 0) was 86.2 / 83.5 / 89.0 (too central to reach a post at walking speed); 0.5-0.7 are flat. Clear limits alone
(no clear for |vy| > 0.3 m/s or depth < 0.15 m): +0.3 / +0.4 / 0 pts; kept for the floor case the gallery lacks.
Stuck fence ball (1v1 only): 2 s at it with < 0.1 m movement -> wait 3 s at the stage point behind where the push-off
puts it. Most of the sim-referee gain is that the sim only nudges with a robot at the ball; alone vs a human (sim_eval
wall) it scored fewer wall balls, so it is off there. Not changed: `wall_margin_m` 0.28. Floor check: the 3-s push-off
with robots waiting, keeper vs close dribbles.

### Fences as segments, open goal mouths, body spacing (2026-12-01 night, floor logs + sim)

Floor (Dec 1, 3.20 x 2.86 m, mouth 1.27, `wall_margin_m` 0.21, `runs/20261202T014050Z-match`): every stuck episode was at a
goal post. 44-67 s: the ball crept over the west line at y -0.49 (crossing max depth 0.149 m in the last 1.5 s, the
referee needs 0.15: **a real goal not counted**, `app.ShotCounter.APPROACH_M`) and sat 0.19 m inside the net by the post
for 23 s; the attacker's targets were clamped to 5 cm short of the line (old mouth band ended 9 cm inside each post, a
16 cm step in the x limit there) and the keeper's guard point was 0.17 m from the attacker, so `_opp_guard` (0.45 m)
kept it away ("return" for 23 s). 111-161 s: ball wedged on the outside of the east post (1.56, -0.67) (red e-stopped:
no Coach, no `wall_wait`), then nudged over the line (depth 0.009 m: never counted) into the pocket at x 1.75.
Earlier run (`20261202T010443Z`, old fit): red's tag dropped out 0.4-1.2 s at a time at x 1.48-1.61 (at its own post,
half under the goal frame), the ball 0.8-1.1 s at (1.26, 0.3-0.6).

Owner rules (Dec 1): margin from the fence only, 0.14 m; mouth and goal interior open; keep a few inches from posts and
nets; bodies >= 6 cm apart in every role, no creeping. Change: `_walls` = side fences, end fences beside each mouth
(margin `wall_margin_m`), each goal's side and back nets (margin robot_radius + `goal_clear_m` 0.08 = 0.26); posts are
segment ends (the larger margin, walked round radially). `_clamp_field` / `_out` / `_fence_guard` use it for every role
(stop line min(robot_radius, margin - 4 cm); superseded by 2033652: min(robot_radius, margin), no push-away); `wall_mouth_m` and the post-wall special case are gone. With depth 0.3 the
deepest centre is line + 0.04 m (not under the frame). `_opp_guard`: stop >= 2 robot_radius + `opp_gap_m` 0.06 for
every role, no walking-pace allowance. 1v1 within `blind_goal_m` 0.5 of a goal line by the mouth with our tag or the ball
older than 0.3 s: ramped hold. Sim: robots may enter goal boxes, fence/net/post contacts by segment, posts stop the ball.

Show 1v1 (scratch harness: real App, show flow, field 3.20 x 2.86 x 1.27, `max_vx` 0.8, 3-s push-off referee, 300 games)
and keeper gallery (1500 floor-like shots, + close / corner):

| per game of 90 s | before (0.21) | after, 0.14 | after, 0.21 |
|---|---|---|---|
| goals (>= 2) | 1.38 (40 %) | 0.71 (15 %) | 0.66 (15 %) |
| robot bumps / hard (> 0.3 m/s) | 5.5 / 0.43 | 2.0 / 0.11 | 2.0 / 0.10 |
| fence touches / would-tip | 1.4 / 0.9 | 3.1 / 2.3 | 0.6 / 0.3 |
| ball stuck >= 3 s (s), of it at a post | 12.4, 0.5 | 14.9, 1.5 | 15.7, 2.0 |
| ball both robots within 0.5 m (duel, s) | 23.2 | 30.5 | 29.4 |
| dwz / dvx events, harsh reversals | 0 / 0 / 0 | 0 / 0 / 0 | |
| gallery saves base / close / corner | 88.8 / 88.9 / 79.4 % | 88.8 / 88.9 / 79.4 % | |

Ablations at 0.14 (150 games): no blind hold 0.59 goals (the hold costs nothing); floor off but no creep 0.86; floor and
creep as before (0.21) 1.20. So the goal drop is the spacing rule (the attacker stops 0.42 m from a keeper instead of
walking the ball through it: longer duels), the geometry costs ~0.15. A side-fence ball now banks 10 deg into the fence
(was 25); a ball in the goal pocket by a post is out of reach (post margin 0.26). Floor checks: fence touches at 0.14
(sim body 0.16 > margin), keeper stepping onto its line and out, the attacker stopping short of the keeper.
Owner, Dec 1 late: default `wall_margin_m` 0.20 (body off the fence; sim fence touches / would-tip 0.6 / 0.3 per game
at 0.21 vs 3.1 / 2.3 at 0.14 in the table above).

### Gait as a decision: `gait_mode` (2026-12-02, sim only)

The walker hard-switches trot -> fast at vx 0.5, so until now the gait was an accident of the vx a phase wanted.
`gait_mode` makes it a choice per match: **auto** (today, default; the full headless sim gives bit-for-bit the same
commands as before, play and base params), **trot** (max_vx capped at gait_lo 0.45), **gallop** (`_gallop`, the entry
gate `_fast_gate` with `gal_*` thresholds every tick, left only past wider `*_out` ones; preset `gallop`). Gallop runs
fast only in dribble route / chase, goto and return, at one speed (`gal_vx` 0.65: the floor walks ~0.6 m/s from 0.6
up), never lifts a want a guard cut, and trots for the touch zone (ball < 0.8 m to enter, < 0.6 m to leave) and the
carry, heading > 20 / 35 deg, a run < 0.8 m beyond the touch zone, a fence 0.6 / 0.4 m ahead, a robot 0.8 / 0.6 m, a
stale pose, backing up. While in or ramping out of the fast gait `gait_tune["fast"]` applies (never looser than the
setting): max_alat 0.4, accel_vx 0.5, decel_vx 0.6, dribble_look_s 0.8, dribble_close 0.45.

First drafts failed in the sim: the gate measured an approach run to the ball, not to the touch zone (fast stints
0.3 s, ~10 gait crossings/min); a fast carry straight at the goal lasted 0.3-0.5 s and often ended in front of the
ball (dr_carry -> dr_route: an overrun); the fast tuning dropped while the command still ramped down from 0.8. All
fixed (run less the touch zone, the carry trots, the schedule follows out.vx, one fast speed).

Headless = real Brain + Sim + Coach, play preset, sim errors on: 30 solo attacks <= 40 s, 30 x 60 s 1v1. App = the
real App via `fc/run.sh sim` + `ctl test match`, 3 x 60 s per mode (niced, 25-38 % loop overruns):

| | auto | trot | gallop |
|---|---|---|---|
| solo: fast-gait share, crossings /min | 6.4 %, 5.4 | 0, 0 | 1.8 %, 2.1 |
| solo: mean speed m/s, goals, median s | 0.251, 26/30, 14.6 | 0.235, 27/30, 15.8 | 0.248, 27/30, 16.3 |
| solo: fast \|vx wz\| max m/s^2 (tilt proxy) | 0.6 | - | 0.40 |
| 1v1: fast share, crossings /min | 0.6 %, 1.1 | 0, 0 | 0, 0 |
| 1v1: mean speed, goals / 60 s, would-tip fence touches in 30 | 0.129, 0.17, 2 | 0.106, 0.23, 6 | 0.127, 0.23, 7 |
| app 1v1: fast share; speed; goals in 3 | 0-1.3 %; 0.23-0.26; 0 | 0; 0.23-0.25; 1 | 0; 0.25; 1 |

On this field (3.25 x 2.87) the ball is nearly always inside the touch zone or the other robot within 0.8 m, so
gallop is fast ~2 % of solo time and ~0 in 1v1; trot costs ~1 s of solo goal time and no 1v1 goals. The gait is not
what limits 1v1 pace (0.11-0.13 m/s mean: duels, guard, spacing). The sim has no tilt: the proxies are |vx wz| in the
fast gait and the crossings. Not built: a fast-gait yaw feedforward (fast_yaw_bias_deg already steers by the walking
direction; a wz offset would override the Pi's IMU heading hold, which owns |wz| < 0.1). Floor: DEMO test 13.

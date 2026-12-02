# Pupper FC status

**As of Tue Dec 1, 2026 (fc-v1 @ 3b4180b; last floor session Mon Nov 30).** Update this page when a capability changes.
Plan and the one open-threads list: [DEMO.md](DEMO.md). Floor procedure: [RUNBOOK.md](RUNBOOK.md). Contract: [SPEC.md](SPEC.md).
App usage: [README.md](README.md). Pi side: [robot/README.md](robot/README.md). Robot 2 card: [PROVISION.md](robot/provision/PROVISION.md).
Design notes and sim tables: [notes/](notes/).

Labels: **robot** = observed on the physical robot; **device-free** = automated tests, replays of logged runs or a
Pi/Docker run with no motion; **sim** = our kinematic sim (`fc.sim_eval`) or MuJoCo. Run IDs are `fc/runs/<id>` (UTC, so
an evening run in California is named after the next day). Run folders stay on the laptop that ran them (gitignored).

## Floor history — robot (blue = `mts`, red = `pupper-red`, purple ball, fenced field ~3.38 × 2.62 m from camera)

| Day | Result |
|---|---|
| **Nov 30** (both robots, preset `play`) | **First two-robot matches** from the Play screen (Home → Ready on the robot cards → Pupper vs Pupper). `20261201T005034Z`: full 90 s, **red 1–0**, both tracked ≥ 99 %, link RTT p95 147 / 246 ms (robots addressed by Tailscale IP). Two other matches ended in falls: **red rolled over** in goal while turning (`20261130T223601Z`: sideways 0.3 + turn 0.65 at once; fallen cutoff fired, E-STOP all paused the match, the run stayed open 12 min) and **blue fell** 14 s in at a raised `max_vx`, low battery (`20261201T004146Z`). Floor faults: mts's `bridge_state.json` zeroed by a power cut (bridge refused to start); red's Wi-Fi radio off in software (fixed, then both joined **Stanford Visitor** with a headless sign-in, red ↔ mts ~8 ms); red's touchscreen does not answer (touch cable); batteries drain fast (blue 44 % → 0 % in ~30 min) |
| Nov 28 (both robots) | Red cloned from mts and brought up. IMU driver **v5** on both. Blue in goal vs Shrish with the pre-shot hedge: 2 × 2:00, **10 of 12** and **6 of 10** on-target shots saved (`20261129T064739Z`, `…065006Z`) |
| Nov 27 evening (walker cap 1.5) | **Speed ladder** (step fwd, `wall_brake` 0.5): `max_vx` 1.0 → ~0.77 m/s and 1.2 → ~1.0 m/s clean; **1.4 fell** on the accel ramp. **Solo dribble** at 1.0: 3/3 open balls. **Goalie** vs Shrish **14/18**. **Show flow** vs Shrish: **blue 5–1** (`071744Z-match`). Calibration (flexing fence tag) and the phone camera dropped: app restarts (both self-heal since) |
| Nov 27 day | False ~10° IMU tilt = accel bias on chip X ([RCA](notes/rca-20261127-tilt.md)); fixed with driver v4 + `imu-level`. Corner ball: walked into the fence and **tipped** |
| Nov 24–25 | Homing, link E-STOP, dead-man 0.32 s, goto within 7 cm, `latency_s` ≤ 0.14; `ballcal`, `rollcal`; dribble v3 6/6 solo |

## What works on the robot

| Capability | Verified by |
|---|---|
| Two robots in one match: Coach, anti-ram, goals counted, full time | **robot** Nov 30 (1 of 3 matches to full time) + **sim** |
| Homing, stand, gentle lie-down, link E-STOP, dead-man, goto, Get up on the stand | **robot** Nov 24–30 |
| Operator UI: robot cards **Home** / **Ready** (`fcctl ready --no-home`), Get up, Lie down; Play modes strip (Pupper vs Pupper); FIELD CAM **Fit field** | **robot** Nov 30. Goalie / Offense / Human vs Pupper tiles never run on the floor |
| Speed: `max_vx` 1.0 and 1.2 clean, 1.4 fell (Nov 27); blue fell at a raised `max_vx` Nov 30. **Preset `play` is now 0.8** (owner, Nov 30) under walker cap 1.5 | **robot** Nov 27 / Nov 30; 0.8 with the softer shaping not yet on the floor |
| Dribble v3 on open balls; keeper (shuffle, lateral response, pre-shot hedge) | **robot** Nov 25–28 (3/3 at 1.0; 78 %, 10/12, 6/10 saves) |
| Show flow (W warm-up, spots, K 3-2-1, 90 s, spin celebration, reset) | **robot** Nov 27 (vs a human), Nov 30 (two robots) |
| Signed UDP link, 50 Hz bridge, 0.25 s dead-man, fallen cutoff 45° (fired 4×), E-STOP latched until Get up / Ready; no cross-talk between robots | **robot** + **device-free** |
| IMU driver **v5** + `fcctl.sh imu-level` on both robots: 0 % bad accel frames | **robot** Nov 28 ([imu-filter.md](notes/imu-filter.md)) |
| Stanford Visitor without a screen (`robot/visitor.sh`, NetworkManager hook) | **robot** Nov 30 on both; the hook changed after that install: reinstall (RUNBOOK step 2) |
| Field from corner tags, `ballcal`, `rollcal`, `robotcal`; run logs, presets, `fc.ctl` | **robot** + **device-free** |

## Since the Nov 30 floor session: NOT floor-tested

Everything below landed after (or during) the Nov 30 session. None of it has run on the floor; the robot-side items
reach the Pis only after a restage.

| Change | Verified by |
|---|---|
| **E-STOP without a bridge + stand retry** (Dec 2 red: stand "not accepted (controller_manager not reachable)", 180 s gamepad wait, ~15 E-STOPs did nothing). `fcctl.sh estop` (latch, kill the running ready, legs off via the bridge's SIGUSR2 or rosq, or stop a homing stack); the app runs it over ssh with no bridge acks or an op in flight and cancels that op. rosq service waits 10 s (was 3), the stand retries itself and fails in ~10 s with "press Ready again"; bridge R3 tries only once discovered (30), acks `legs_off`; status "unknown" (not fault) on one missed answer; ssh never on a shared master; tilt gate waits 8 s for the first IMU sample | **device-free** (fcctl in docker, fake ssh app tests); not yet on a robot |
| **Softer shaping** (d3ce1c3, after the falls): `play` max_vx 0.8, max_wz 1.2, accel/decel_wz 1.5, accel_vx 0.8, decel_vx 1.2; `brain.shape` caps \|vx·wz\| at 0.4 m/s²; a pose > 0.3 s old decays the turn. Earlier the same day 3d5917a capped sideways speed while turning ([brain.md](notes/brain.md#softer-shaping-after-the-nov-30-falls-2026-11-30-evening-sim-only)) | **sim**: fast-turn / vx·wz / dvx/dt events ~0 (were 108 / 9 / 133 per min); goals 1.26 → 1.09 per game |
| **Keeper**: `goalie_vmax` 0.45 (an agent's choice), `gk_accel_vx` 1.2, guard toward the ball-goal line (`gk_line_min` 0.6), no clear of a crossing / on-the-line ball (908962c) | **sim**: gallery saves 89 / 91 % (base / close) |
| **Stuck fence ball**: 1v1 robot waits 3 s behind the referee's push-off after 2 s at a stuck ball (e87989e) | **sim**: would-tip fence touches 0.7 → 0.4 per game, show goals 1.23 → 1.34 per 90 s |
| **Fence / goal / spacing (owner rules, Dec 1)**: one boundary for every role = fence segments (`wall_margin_m` **0.20**, default, owner Dec 1 late: body off the fence) + open goal mouths (robot may stand on / just inside its line, centre ≤ line + 0.04 m: not deep under the frame where tags drop out); posts and nets keep the body `goal_clear_m` 0.08 away; bodies ≥ 6 cm apart in every role, no creeping at the stop line (`opp_gap_m`); 1v1 at a goal with own tag or ball unseen > 0.3 s: hold | **sim** (show 1v1, 3.20 × 2.86, mouth 1.27, 3-s referee, 300 games): bumps 5.5 → 2.0, hard 0.43 → 0.11 per game; goals 1.38 → 0.71 per 90 s (spacing: the attacker no longer pushes through the keeper); at 0.14 sim fence touches 1.4 → 3.1, would-tip 0.9 → 2.3 per game (body reach 0.16 > margin) vs 0.6 / 0.3 at 0.21. Keeper gallery unchanged (88.8 %) |
| **Goal counting from the ball track** in the goalie test and the camera match referee (`ShotCounter.goal_seen`): the whole ball over the line (≥ ball radius) for 2 fixes, entered through the mouth + 0.1 m (crossing interpolated; a tracking gap ≤ 1 s, or ≤ 5 s from ≤ 0.4 m out, is fine), once per goal (re-arms when the ball is 0.3 m back in play). Not goals: a ball on the line creeping over in jitter, wide of the mouth, first seen in the goal, turning up from far out. The fitted goal lines (corner-tag rectangle) sit ~3–17 cm in front of the recessed physical mouths (Dec 1 calibration, goal_edit empty), so "whole ball over" reads as "ball centre at / just behind the posts" | **device-free**: replays of the Dec 1 matches match the video (20261202T010443Z: 0 goals, was 1 false; 20261202T014050Z: 2 goals pushed into the bottom corners, was 0) and the Nov 29 cases (tests/test_goal_tracks.py) |
| **UI**: cards follow `fcctl status` (no lost clicks, legs-off robot = down so Get up works); one question at a time (Enter = yes); **Home all / Ready all**; failure reasons on the card; **Battery** (idle only) with a red line and a swap warning below 25 %; PAUSED prompt + auto-end after 180 s | **device-free** + dry-run clicks |
| **Network**: `fc/run.sh net status/add/prefer/up/join` on both robots, `camera --venue <name>` ([venues.json](config/venues.json): coda > visitor > tplink > tailscale; CODA SSID still `CODA-TBD`); app ssh falls back to the robot's mDNS name / venue address when the Tailscale host is silent 3 s (77ffcb2); robot POV feed follows the resolved address | **device-free** (fake nmcli/ssh tests) |
| **Robot side** (restage both): durable bridge state (70a0d18), `fcctl battery` + faster ready check (34b8e95), updated Visitor hook, Tej's software removed (stage deletes the Pi's `vendor/`; tag `archive/tej-u6-vendor`) | **device-free** |
| **Raised corner tags** (Dec 1, tags on the fence corners): `eye_field_tag_height` (+ optional `eye_field_tag_height_<id>`) is the tags' world z in the field fit and the pose re-solve, so the field rectangle is on the floor under the tag centres; taking raised tags as floor put the camera h too low and floor readings d·h/H short of the fence (~20 cm at a corner for h 0.3 m, H 2.5 m). One height for all = exact lift of the live calibration (no re-fit) | **device-free** (synthetic 2.5 m camera, tags at 0.3 m: floor/robot positions < 1 cm, field size exact; uneven heights < 2 cm). Height not yet measured on the floor |
| **Fit to the measured field** (`eye_fit_measured_field`, opt-in, off by default): Fit field puts the corner tags' centres on field.json's rectangle (at their heights) before the lens sweep, instead of the free survey layout, which fits lens angles 85-110 deg about equally (Dec 1: 93 deg / 2.8 m picked for a camera taped at 2.46 m) | **device-free** (synthetic 103 deg / 2.44 m camera, 1 px corner noise: free fit 109 deg / 2.27 m, measured fit 102.5 deg / 2.46 m; offline on one Dec 1 frame: 103 deg / 2.44 m with field 3.25 x 2.87). Not yet run on the floor |
| **Field overlay + Edit goals** (Dec 1 asks): Home camera card, Play camera view and /frame.jpg draw the fitted fence, the keep-in band (`wall_margin_m`, dashed), both goal mouths with posts, centre line/circle/spot and kickoff spots, labelled while idle, faint in play, **F** hides. **L** (or Edit goals on the camera card), idle + camera only: arrows move the selected goal the way they point on the picture (1 cm, Shift 5 cm), +/− mouth width, X other goal, Enter saves `goal_edit` in [field.json](config/field.json), Reset removes it. Brains, keeper, referee and match flow get the edited goals through a play frame ([goals.py](goals.py)); the fence shifts by the edit in that frame | **device-free** (tests/test_goals.py) + synthetic-camera clicks |
| Recordings survive an app crash (fragmented MP4); `run.sh camera` keeps the Mac awake (`caffeinate`) | **device-free** |
| **Gait mode** (Dec 2, `gait_mode`, default auto = unchanged): trot (never the fast gait) or gallop (fast gait only on clean open runs, trot for the touch zone, carry, turns, fences, robots; gentler fast-gait tuning); preset `gallop` ([brain.md](notes/brain.md#gait-as-a-decision-gait_mode-2026-12-02-sim-only)) | **sim**: auto bit-for-bit; on the demo field gallop is fast ~2 % of solo time, ~0 in 1v1; trot scores solo ~1 s slower, same 1v1 goals. Not floor-tested (DEMO test 13) |

Older, still unconfirmed on the floor: self-healing calibration (replays only), camera reconnect without restart
(Nov 30 showed CAMERA PAUSED twice and recovered), Get up from the belly after a real fall, wall/corner balls,
`--back-cap` (not staged; ladder in [walker-backward.md](notes/walker-backward.md)).

## Robot 2 (`red`, tag 11)

Cloned from mts Nov 28 ([PROVISION.md path A](robot/provision/PROVISION.md#path-a-clone-mts-used-nov-28)); `ssh
pupper-red`, Tailscale node `pupper-red`; `provision.sh --check` 20/21 (no paired DualSense). Homes in 3.6 s; IMU v5,
`imu-level check` 0.01°. Played Nov 30. Still missing: its own DualSense (R3), `robotcal red`, the east/west step test,
a rigid tag mount, a working touchscreen cable.

## Known limits

- **Falls**: 2 in 3 two-robot matches Nov 30; the fixes are sim only.
- **Batteries**: blue went 44 % → 0 % in ~30 min Nov 30; low charge likely contributed to its fall.
- **Goals per game**: sim show ~1.1–1.3 per 90 s (target ≥ 2); corner traps are the main loss.
- **Keeper speed**: the walker's backward cap 0.3 m/s limits saves ([walker-backward](notes/walker-backward.md)).
- **Network**: a wireless phone camera drags the laptop's Wi-Fi (link RTT up to 1.4 s): phone on its USB cable.
  Venue networking is untested at CODA.
- **Per-robot tuning**: eye offsets per robot are wired (`config/robots/<id>.json`; red on defaults); the brain's
  `act_lag_s` per robot is not.

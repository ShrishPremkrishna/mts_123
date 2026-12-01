# Pupper FC status

**As of Mon Nov 30, 2026 (first two-robot matches on the floor).** Update this page when a capability changes.
Plan and open threads to Dec 3: [DEMO.md](DEMO.md). Floor procedure: [RUNBOOK.md](RUNBOOK.md). Contract: [SPEC.md](SPEC.md).
App usage: [README.md](README.md). Pi side: [robot/README.md](robot/README.md). Robot 2 card: [PROVISION.md](robot/provision/PROVISION.md).
Design notes and sim tables: [notes/](notes/).

Labels: **robot** = observed on the physical robot; **device-free** = automated tests, replays of logged runs or a
Pi/Docker run with no motion; **sim** = our kinematic sim (`fc.sim_eval`) or MuJoCo. Run IDs are `fc/runs/<id>` (UTC, so
an evening run in California is named after the next day). Run folders stay on the laptop that ran them (gitignored).

## Floor history — robot (blue = `mts`, red = `pupper-red`, purple ball, fenced field ~3.38 × 2.62 m from camera)

| Day | Result |
|---|---|
| **Nov 30** (both robots, preset `play`) | **First two-robot matches** (Pupper vs Pupper from the Play screen, Home → Ready on the robot cards). `20261201T005034Z`: full 90 s, **red 1–0**, both robots tracked ≥ 99 %, link RTT p95 147 / 246 ms (robots addressed by Tailscale IP that session). Earlier matches: **red rolled over** in goal ~77 s in (`20261130T223601Z`: taking over the keeper 40–75° off its slide heading, sideways 0.3 + turn 0.65 at once; fallen cutoff fired, E-STOP all paused the match, the run stayed open 12 min, video never closed) and **blue fell** 14 s in with `max_vx` raised (`20261201T004146Z`; red scored meanwhile). Fixes: keeper/turning shaper 3d5917a and PAUSED prompt + auto-end b35547f (below). A power cut left mts's `bridge_state.json` zeroed, so its bridge refused to start and Ready stood it with no link (fixed 70a0d18). Red's Wi-Fi radio was off in software; with it on, both robots joined **Stanford Visitor** and the sign-in ACCEPT was pressed headlessly (6069257; red ↔ mts ~8 ms). LAN RTT p95 ~16–21 ms early in the session |
| Nov 28 (both robots) | Red cloned from mts and brought up (section below). IMU driver **v5** on both. Night, blue in goal vs Shrish with the pre-shot hedge: 2 × 2:00, **10 of 12** and **6 of 10** on-target shots saved (`20261129T064739Z`, `…065006Z`), link p95 ~84 ms |
| Nov 27 evening (preset `play`, walker cap 1.5) | **Speed ladder** (step fwd, `wall_brake` 0.5): `max_vx` 1.0 → ~0.77 m/s, 1.2 → ~1.0 m/s, both clean; **1.4 fell** (`065952Z-step`: heading 6° → 50° in 0.2 s on the accel ramp). Steady veer ~8° right. **Solo dribble** at 1.0: 3/3 open balls (11.7, 8.6, 6.8 s). **Goalie** vs Shrish after the keeper lateral fix 0eafdc5: **14/18 (78 %)**, visible 99 % (`072833Z`). **Show flow** (warm-up, spots, 3-2-1, 90 s vs Shrish): **blue 5–1**, visible 93 % (`071744Z-match`). Link RTT p95 ~75–80 ms (CS.Test.PSK). Calibration dropped twice (corner tag on a flexing fence) and the phone camera once: each needed an app restart (self-healing calibration and camera reconnect since built) |
| Nov 27 day | False ~10° IMU tilt = accel **+3.05 m/s² bias on chip X** ([RCA](notes/rca-20261127-tilt.md)); fixed with driver v4 + `imu-level`. Corner ball: walked into the fence and **tipped** (before the fence margin). vs a human: defence weak, slow |
| Nov 25 | `ballcal`, `rollcal` (`ball_decel` 0.149), field from camera. **Dribble v3**: 6/6 solo from anywhere (8.6–20.3 s). vs a human 0–3. An I2C hang froze the IMU ([robot/README.md](robot/README.md#i2c-bus-change-on-mts-2026-11-25-operator-approved)) |
| Nov 24 | Homing 24–27 s, link E-STOP, dead-man 0.32 s, goto ×3 within 7 cm, `latency_s` ≤ 0.14, 0 falls in 8 pushes at cap 0.8. Campus Wi-Fi RTT p95 ~200–250 ms idle |

## What works

| Capability | Verified by |
|---|---|
| Two robots in one match: Coach, anti-ram, goals counted, full time | **robot** Nov 30 (one 90 s match to full time, 1–0; two earlier matches ended by falls) + **sim** |
| Homing, stand, gentle lie-down, link E-STOP, dead-man, goto | **robot** Nov 24–30 |
| Operator UI: robot cards **Home** (on the stand) / **Ready** (on the floor, `fcctl ready --no-home`), Get up, Lie down; Play modes strip; FIELD CAM **Fit field** | **robot** Nov 30 (Home → Ready → Pupper vs Pupper on both robots) + **dry-run** + tests. Goalie / Offense modes not yet on the floor |
| Speed: clean up to `max_vx` 1.2 (~1.0 m/s); **play at 1.0** (1.4 fell on the ramp). Walker cap 1.5 via `_stack` | **robot** Nov 27; sim 0/24 falls at 1.4 did not predict the fall ([fast-gait §6](notes/fast-gait.md)) |
| Dribble v3 on open balls at `max_vx` 1.0 + `wall_brake` 0.5 | **robot** Nov 25, Nov 27 (3/3) |
| Keeper (shuffle mid-mouth, lateral response 0eafdc5, pre-shot hedge 10e77b6) | **robot** Nov 27 (78 %), Nov 28 (10/12, 6/10 on-target saves) |
| Show flow (W warm-up, walk to spot, K 3-2-1, 90 s, spin celebration, reset) | **robot** Nov 27 (one robot vs a human, 5–1), Nov 30 (two robots) + sim |
| Signed UDP link, 50 Hz bridge, 0.25 s dead-man, fallen cutoff 45° (fired Nov 27 ×2, Nov 30 ×2), E-STOP latched until Get up / Ready; no cross-talk between the two robots | **robot** + **device-free** |
| IMU driver **v5** (SHTP continuation fix) + `fcctl.sh imu-level` on both robots: 0 % bad accel frames (v4: 5–8 %) | **robot** Nov 28 ([imu-filter.md](notes/imu-filter.md#v5-shtp-continuation-reads-2026-11-28-installed-on-red)); mts chip still biased ([RCA](notes/rca-20261127-tilt.md)) |
| Touchscreen on at boot for Wi-Fi setup; `touch.sh` unbinds the GT911 while a stack runs | staged on both robots Nov 28, stacks run with it Nov 28–30; **device-free** tests |
| Stanford Visitor without a screen: `robot/visitor.sh join` (radio on, join, headless ACCEPT) + the NetworkManager hook that presses ACCEPT on join | **robot** Nov 30 (both); hook installed on both Nov 30 16:19, fired on red after a reconnect |
| Field from corner tags, `ctl ballcal`, `rollcal`, `robotcal`; Play screen, `/ops`, run logs, presets, `fc.ctl` | **robot** + **device-free** |

## Built, not yet confirmed on the floor

| Change | Verified by |
|---|---|
| **Keeper/turning fall fix** (3d5917a, after red's Nov 30 rollover): shaper caps sideways speed while turning (`vy_wz_full` 1.0), guard `gk_accel_vx` 2.2, shuffle 0.4 Hz | **sim** (combo ticks 5.8 → 0.4 %, gallery saves 91.8 → 91.2 %, [brain notes](notes/brain.md)); floor check with red in goal |
| **PAUSED prompt + auto-end** (b35547f): Play names why (E-STOP: BLUE, RED / Space / P), Resume = Get up then P, End match = E; a pause nobody resumes ends the match after `pause_end_s` (180 s; the clock waits while a Get up / Ready runs) and closes summary + video | **device-free** + **sim** (clicked through) |
| **Cards follow fcctl status** (cba8d70): a robot latch clears on a later status saying stack off (reboot / battery swap → Home) or standing unlatched; legs off while expected standing = **down** (one big Get up, G works); background `fcctl status` for stale robots; cards update in place so clicks are no longer lost to the 10 Hz re-render | **device-free** (tests) + **dry-run** (clicked) |
| **Demo network** (`fc/run.sh net status/add/prefer/up <venue>` on both robots over ssh via `robot/net.sh`; `fc/run.sh camera --venue <name>` asks each robot its address; `config/venues.json`: coda > visitor > tplink > tailscale) | **device-free** (fake nmcli/ssh tests); stage `robot/` to both, then `net status` + `net up tplink` + `--venue tplink` at home ([RUNBOOK](RUNBOOK.md#network-on-demo-day)) |
| Durable bridge replay-state save (70a0d18): fsync before rename; a zeroed file starts fresh | **device-free** (tests); restage both robots |
| **Self-healing calibration** (saved `config/eye_cal.json`, per-tag monitor, pose-only re-solve, `CAL SUSPECT` banner, Fit field) | **device-free**: replays of three Nov 27 runs keep a pose on 100 % of frames; did not drop on Nov 30 (not counted) |
| **Camera reconnect without an app restart** (capture child respawned on stall/freeze/hang) | **device-free** (fake-camera tests); floor check: unplug/replug the phone mid-run. Nov 30 showed CAMERA PAUSED twice in one match (frozen feed), recovered |
| **Fall safety**: `ready`/`getup` refuse above 25° tilt (exit 6); **Get up** without homing; 2 s rejoin hold; link return = zero + 0.5 s hold | **device-free** + **sim**; Get up re-armed red on the stand Nov 28 (**robot**); from the belly after a fall not yet timed |
| **Softer shaping after the Nov 30 falls**: `play` max_wz 1.2, accel_wz/decel_wz 1.5, accel_vx 0.8, decel_vx 1.2, max_vx 0.8; shape caps vx·wz at 0.4 m/s², a pose > 0.3 s old decays the turn, keeper gk_accel_vx 1.2 / goalie_vmax 0.45 ([brain.md](notes/brain.md#softer-shaping-after-the-nov-30-falls-2026-11-30-evening-sim-only)) | **sim**: fast-turn / vx·wz > 0.4 / dvx/dt > 1.3 events ~0 (were 108 / 9 / 133 per min); goals 1.26 → 1.09 / game, gallery saves 91 → 85 %. Floor check: 10 min 1v1, 0 falls, tilt > 20° < 0.5 % |
| **Keeper + goalie scoring + stuck fence balls** (7df7af9, 908962c, e87989e): goalie test goals from a tracked line crossing (replays of Nov 27/29 runs match the video); keeper guards toward the ball-goal line (`gk_line_min` 0.6), no clear of a crossing / on-the-line ball; 1v1 robot waits for the push-off after 2 s at a stuck fence ball | **device-free** replays + **sim**: gallery saves 85 / 81 → 89 / 91 % (base / close), show goals 1.23 → 1.34 with a 3-s push-off, would-tip fence touches 0.7 → 0.4 / game ([brain.md](notes/brain.md)). Floor check: keeper vs close dribbles, robots waiting at a corner ball |
| Fence margin + bank shots (`wall_margin_m` 0.28); referee pushes a trapped fence/corner ball off after ~3 s | **sim** (would-tip 228 → 2); wall/corner balls not floor-tested (the fence is bent) |
| `--back-cap 0.30..0.60` (walker backward cap; default 0.3 unchanged) | **device-free** tests only, not staged; ladder in RUNBOOK row B |
| Long shot; board blob tracking; gyro heading between tags; autoplay; robot POV feed | **sim** / **device-free** |

## Robot 2 (`red`, tag 11)

Cloned from mts on Nov 28 (live file copy onto a USB drive + offline identity reset,
[PROVISION.md path A](robot/provision/PROVISION.md#path-a-clone-mts-used-nov-28)). `ssh pupper-red`, LAN 10.5.6.37
(this site), Tailscale node `pupper-red`; `provision.sh --check`: 20 pass, 1 fail (no paired DualSense). Homes 12/12 in
3.6–3.7 s; IMU v5, `imu-level check` 0.01°. Legs moving on the stand (Nov 28, both robots): walk/turn/strafe pulses up
to 1.0 m/s, IMU ok, loss ≤ 0.07 %, Pi 50–52 °C. 61 signed packets addressed to the other robot (incl. an E-STOP)
rejected by each bridge. Played its first matches Nov 30 (above). Still missing: its own DualSense (R3), a rigid tag
mount, `robotcal red` and the east/west step test for its eye yaw offset, a reliable touchscreen cable.

## Known limits

- **Falls**: 2 in 3 two-robot matches on Nov 30 (red in goal while turning, blue at a raised `max_vx`). Fix for the
  first is sim-only. The DEMO gate is 10 min on the floor with 0 falls.
- **Keeper speed**: the walker's backward cap 0.3 m/s limits saves ([walker-backward](notes/walker-backward.md)).
- **Goals per game**: sim 1v1 at 1.0 gives ~1.0 goals per 90 s (target ≥ 2); corner traps are the main loss.
- **Network**: a wireless phone camera drags the laptop's Wi-Fi (link RTT up to 1.4 s); the phone stays on its USB-C
  cable (the eye warns). Venue network fallbacks are an open thread in [DEMO.md](DEMO.md#open-threads-to-dec-3).
- **Per-robot tuning**: eye offsets per robot are wired (`config/robots/<id>.json`; red on defaults); the brain's
  `act_lag_s` per robot is not.
- **Clone script** `robot/provision/clone_live.sh`: guards and dry-run tested; its erase/copy steps have not run from
  the repo copy.

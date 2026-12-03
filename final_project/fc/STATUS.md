# Pupper FC status

**As of Wed Dec 2, 2026 night (fc-v1 @ bb3f67d; last floor session Dec 2, ~03:00 local).** Update this page when a
capability changes; replace superseded claims instead of appending.
Plan and the one open-threads list: [DEMO.md](DEMO.md). Floor procedure: [RUNBOOK.md](RUNBOOK.md). Contract: [SPEC.md](SPEC.md).
App usage: [README.md](README.md). Pi side: [robot/README.md](robot/README.md). Laptop changes and how to undo them:
[notes/mac-setup.md](notes/mac-setup.md). Design notes: [notes/](notes/).

Labels: **robot** = observed on the physical robot; **device-free** = automated tests, replays of logged runs or a
Pi/Docker run with no motion; **sim** = our kinematic sim (`fc.sim_eval`). Run IDs are `fc/runs/<id>` (UTC, so an
evening run in California is named after the next day). Run folders stay on the laptop that ran them (gitignored).

## Floor history — robot (blue = `mts`, red = `pupper-red`, purple ball, field 3.25 × 2.87 m)

| Day | Result |
|---|---|
| **Dec 2** (both robots, preset `play`, phone on USB, AWDL off) | Ten matches. Link solid once the laptop's Wi-Fi was fixed: loss 0 %, RTT p95 ~12 ms (was 147–383 ms). Falls: none in the last three matches; earlier tilts up to 35.7° (`080141Z`) traced to gait changes, braking and turning in the fast gait → gait commitment, fast-gait gate, sideways cap. Last match `105229Z`: full 300 s, **blue 1–0** (goal at 6.6 s), max tilt 18.4°, but the ball sat by a fence **88 % of the time**: the attacker pinned it there ~80 s twice (root cause below, fixed device-free). `090914Z`: 0–0, every push into the keeper → striker aims away from the keeper, keeper reacts later. `083907Z`: a dead ball pressed between the two robots 60 s. Faults: red failed to start (the Pi clock jumped; fixed, staged); red's software stand gave up after one 3 s lookup and ~15 E-STOP presses did nothing (no drive bridge yet; fixed, staged, not floor-tested); red's back-right motor fidgets (check pending) |
| Dec 1 night | Laptop Wi-Fi stalls (0.4 s every 0.5 s) traced to macOS AWDL; turned off, guard daemon installed ([mac-setup](notes/mac-setup.md)). Raised corner tags + fit to the measured field; goal counting from the ball track matches the video |
| **Nov 30** (both robots) | First two-robot matches: `20261201T005034Z` full 90 s, **red 1–0**. Two others ended in falls (red rolled over turning in goal; blue at a raised `max_vx`, low battery) |
| Nov 28 | Red cloned from mts. IMU driver **v5** on both. Blue in goal vs Shrish: **10 of 12** and **6 of 10** saves |
| Nov 27 | Speed ladder: `max_vx` 1.0 / 1.2 clean, **1.4 fell**. Solo dribble 3/3. Goalie vs Shrish 14/18. Show flow vs Shrish **blue 5–1**. False IMU tilt fixed ([RCA](notes/rca-20261127-tilt.md)); a corner ball walked into the fence and **tipped** |
| Nov 24–25 | Homing, link E-STOP, dead-man, goto within 7 cm, `ballcal`, `rollcal`, dribble 6/6 solo |

## What works on the robot

| Capability | Verified by |
|---|---|
| Two robots in one match: Coach, anti-ram, goals counted, full time | **robot** Nov 30, Dec 2 (full time at 90–300 s) |
| Homing, stand, gentle lie-down, link E-STOP, dead-man, goto, Get up on the stand | **robot** Nov 24 – Dec 2 |
| Operator UI (the Dec 2 two-screen version): robot cards Home / Ready, Get up, Lie down; Pupper vs Pupper; Fit field | **robot**. Replaced by the one screen below (not floor-tested) |
| `play` shaping (Dec 2): max_vx 0.8, accel 0.6 / decel 1.0, max_alat 0.6, gait commitment, fast-gait gate, sideways cap in the fast gait, one dribble speed law | **robot** Dec 2 (last three matches: no falls, max tilt 9.7–18.4°) |
| Striker aims away from the keeper (`aim_open_m`), keeper reacts 0.35 s late (`gk_lag_s`), keeper sweeps a dead ball at its mouth (`gk_sweep_v`) | **robot** Dec 2 `105229Z` (on; one match) |
| Signed UDP link, 50 Hz bridge, 0.25 s dead-man, fallen cutoff 45°, E-STOP latched until Get up / Ready | **robot** + **device-free** |
| IMU driver v5 + `imu-level` on both robots | **robot** Nov 28 |
| Phone camera on its USB cable, AWDL off with the guard daemon: link RTT p95 ~12 ms | **robot** Dec 2 |
| Pi clock jumps no longer break start / ready deadlines (`/proc/uptime` clock) | **robot** Dec 2 (red started after the fix) |
| Field from corner tags, `ballcal`, `rollcal`, `robotcal`; run logs, presets, `fc.ctl` | **robot** + **device-free** |

## Since the Dec 2 floor session: NOT floor-tested

How to check each on the floor and where to look when one fails: [RUNBOOK "Untested on the floor"](RUNBOOK.md#untested-on-the-floor-built-dec-2-night-check-on-first-use).
All of it is on fc-v1; the robot side is staged on both robots (`sha_check` MATCH; no robot file changed since). The app
picks it up on its next start.

| Change | Verified by |
|---|---|
| **Fence play, one root cause** (`105229Z`): the brain modelled the robot as a 0.18 m circle kept 0.2 m off the fence, which forced a 40–45° push into the fence for a ball on it; the fence guard then cut the push, and the dribble ramped from that cut command, so the trims compounded to ~0.02 m/s. Fixes: the body is an **oriented footprint** near fences (`body_half_w` 0.12, `body_half_l` 0.17, `body_margin` 0.02 m, conservative until measured: walking along a fence needs its half-width, facing it its half-length); the **dribble ramps from its own plan** (guards still trim the output; `_smooth` still limits real acceleration); guards assume only the braking the shaping delivers | **device-free**: replay of `105229Z` t 90–100 / 24–34 s: push 20° into the fence (was 35–45°), forward 0.37–0.39 m/s (logged 0.00–0.03). **sim** (footprint only, 30 matches): would-tip 79 → 38, fence contacts 194 → 115, goals 21 → 27 |
| **Fence rules**: a ball on our own end fence is pushed away from our mouth (was toward it); a corner ball = touching both fences, latched until it moves 0.15 m (was a 0.32 m box that flipped 11× in 70 s); never a push more than 60° into a fence. **Deleted**: the fence back-off (`wall_room_*`), the bank shot, the stuck-escape (`_unstick`, dead since the crawl), `corner_vmax`; `wall_along_deg` is a constant | **device-free**: `105229Z` replay corner holds 14 → 2; own-end set piece: ball into our mouth area 36 → 0 of 60 |
| **Shot** (`shot_vx`): through the ball at trot speed near the goal; the re-strike loop near the keeper fixed. **Off** in the presets | **sim** only |
| **Gait mode** (`gait_mode`, default auto = unchanged): trot or gallop; preset `gallop` | **sim** only (DEMO test 13) |
| **Bridge start crash** (in 8e47eaf, found by Tej on the Dec 2 afternoon floor): the UDP thread called `legs_off_now` before it was defined, so a bridge started while the app was sending died on its first packet ("READY RAN, NO LINK", both robots). Fixed in 395ecea (Tej), staged by Tej on both robots | **robot** (Tej, Dec 2: both linked after the fix). Not yet re-checked with `sha_check` against fc-v1 (robots were off) |
| **Ready**: the software stand retries through ROS discovery (10 s budget per lookup, ~10 s of retries, then "nothing moved, press Ready again"); no 180 s gamepad wait; one missed status answer reads "unknown", not a fault | **device-free** (fcctl tests in Docker, 70 passed) |
| **E-STOP with no bridge**: for a robot with no bridge acks or a Home / Ready / Get up in flight, the app also runs `fcctl.sh estop` over ssh: latch, cancel the Ready, legs off via the bridge if one runs, else stop homing or switch the legs off and confirm. The card says "NOT CONFIRMED, press again" otherwise. Over ssh it takes seconds, not ms | **device-free** (Docker: fcctl + ROS e-stop tests). First floor check: E-STOP mid-stand, robot on the stand |
| **Timeouts**: the Pi always times out before the laptop (ready / getup 300 s, down 150 s); IMU first-sample wait +8 s; bridge R3 retries only once the service is found, ack says `legs_off` | **device-free** |
| **No hand commands**: `fc/run.sh camera` resolves each robot's address itself (venue `auto`); ssh accepts a robot's key at a new address (a changed key still fails); the app's ssh never rides a shared connection (`ssh -O exit` no longer needed) | **device-free** + a live lookup of both robots Dec 2 |
| **Camera reconnect**: a reopening phone that shows frozen warm-up frames gets 15 s, not 1 s | **device-free** |
| **One operator screen** (`/`): top bar with STOP ALL / E-STOP ALL; field; game column Start / Pause-Resume / Restart / End, Who plays, match length; robot strip (state, battery always, link, tilt, seen, last error, every action visible, It fell → Get-up steps) and Camera card. No Home screen, drawer, More, modes strip, robot-camera tiles; no match keys (Space / Esc only). Every press shows Sending / Sent at once (was: nothing until the next poll) | **device-free** + **sim**: the whole flow clicked through at 1440×900 and 1280×800 (Start, Pause, Restart, It fell, Get up, Resume, End); UI tests. Real ssh timing and battery display not seen |
| **Match controls**: one match at a time (K / Start, tests, free play, preset load refused mid-match; Restart asks); Reset refused while paused; a playing robot's link drop or no robot seen 3 s pauses the match (`114551Z` ran to full time with both links lost); a goal during a pause from play counts | **device-free** (tests) + **sim** |

## Robot 2 (`red`, tag 11)

Cloned from mts Nov 28 ([PROVISION.md](robot/provision/PROVISION.md#path-a-clone-mts-used-nov-28)); played Nov 30
and Dec 2. Still missing: its own DualSense (R3), `robotcal red`, a rigid tag mount, a working touchscreen cable; its
back-right motor fidgets (joint-data check pending).

## Known limits

- **Fence play**: the fixes above are device-free only. The body footprint is a guess until measured.
- **Goals**: 1–0 in the last 300 s match; target ≥ 2 per game.
- **Turning at a fence** is not guarded: the guard caps translation only, and a robot turning on the spot at 0.14 m
  can swing a body corner (reach ~0.21 m) into the fence.
- **E-STOP over ssh** depends on Wi-Fi and takes seconds; once a robot stands, the UDP E-STOP and R3 are the fast stops.
- **Batteries**: drain fast (blue 44 % → 0 % in ~30 min Nov 30).
- **Keeper speed**: the walker's backward cap 0.3 m/s limits saves ([walker-backward](notes/walker-backward.md)).
- **Venue networking** is untested at CODA. Wired Ethernet for the laptop is the robust option.

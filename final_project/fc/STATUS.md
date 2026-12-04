# Pupper FC status

**Final state.** Pupper FC was demoed on Thu Dec 3, 2026 at CODA (Stanford). The release that ran is git tag
`demo-2026-12-03`; every later commit is docs, comments and cleanup. This page says what works and how each claim
was verified. When a capability changes, replace the claim; do not append.

Start page: [HANDOFF.md](HANDOFF.md). Plan as run and the one open-threads list: [DEMO.md](DEMO.md). Floor procedure:
[RUNBOOK.md](RUNBOOK.md). Contract: [SPEC.md](SPEC.md). App usage: [README.md](README.md). Pi side:
[robot/README.md](robot/README.md). Laptop changes and how to undo them: [notes/mac-setup.md](notes/mac-setup.md).

Labels: **robot** = observed on the physical robots; **device-free** = automated tests, replays of logged runs or a
Pi / Docker run with no motion; **sim** = our kinematic sim (`fc.sim_eval`). Run IDs are `fc/runs/<id>` (UTC: an
evening run in California carries the next day's date; subtract 8 h). Run folders stay on the laptop that ran them
(git-ignored), so a fresh clone has none: each holds `events.jsonl` (`ev` = what the app said, `m` = match phase and
score), `summary.json`, `params.json` and `overhead.mp4`. **The owner's run folders, the demo-day ones and their
videos included, were deleted at the wrap-up (Dec 4).** The run IDs below are kept as names for what was read from
them before that; the claims can no longer be re-checked against the logs.

## Demo day (Dec 3, 2026, CODA)

- **Release that ran:** tag `demo-2026-12-03` = laptop app at `0fcd688` plus the field size in `09a80e3`. Both
  robots held the same robot files (`sha_check` MATCH, 52 files, staged 18:35-18:42). Commits after the tag changed
  comments in `robot/` (no code: every file's syntax tree is identical to the tag's), so `sha_check` reports a
  mismatch against the robots until they are restaged; the robots hold the demo files.
- **Owner:** "The demo went great."
- **Tests that day (device-free):** the `--fast` set at `0fcd688`: 878 passed, 0 failed, 81 skipped, 15 deselected.
  The Linux-only tests were not run ([DEMO open threads](DEMO.md#open-threads-future-work)).
- **Field and settings (robot, run folders' `params.json`):** fitted field 3.19 × 2.91 m, goal mouth 1.27 m, preset
  `play` (`max_vx` 0.8, `free_kick` blue, `gk_commit` 0.7, `gk_lag_s` 0.6, no celebration, kickoff restarts).

**What the run folders show (robot).** Local time; run names are `20261204T<id>-match`.

| Time | Run | Who played | What happened |
|---|---|---|---|
| 19:13 | `031353Z` | both, free kick only | Free kick **goal**: blue took the kick pose, KICK, walker back (bridge phases blending → armed → playing → returning → done). Ended by the operator after it |
| 20:17 | `041723Z` | both | Free kick abandoned (`Blue: not seen`); ended by the operator after 57 s, no play |
| 20:18 | `041821Z` | both, 120 s match | Free kick **goal** by blue (not counted in the score), then **red 1-0** (goal at 60.6 s), played to full time. Max tilt 12.2° / 9.0°. Four link drops (three blue, one red), each back within 3 s by itself; the match never paused. Loss ≤ 0.1 %, RTT p95 262 ms blue / 176 ms red |
| 20:21 | `042135Z` | both | Free kick skipped (END FREE KICK). **Blue 1-0** after 5.2 s of play. At 35 s (20:22:10), while the robots walked back to their spots, the operator pressed E-STOP ALL: both robots confirmed legs off within 0.1 s. Nobody resumed; the match ended itself after 3 min paused |
| 20:37 | `043713Z` | **blue alone** (red still E-STOP-latched from 20:22 and never on camera), 300 s match | **Blue scored twice** (46.4 s, 104.7 s). Later the match paused on `NO CAMERA: no robot seen`; during the pause a goal for red was counted (2-1). Nobody resumed; it ended itself after 3 min paused. No link drop (five 0.4 s ack stalls), loss 0.3 %, RTT p95 142 ms, max tilt 19.6° |

Notes on reading them:
- No fallen-robot cutoff fired in any of these runs.
- In `042135Z` the first log line of the stop is `E-STOP blue (robot: link)`. That is the same operator press: the
  bridge's reason `link` means "an E-STOP packet arrived" (`drive_bridge.py`), and blue's ack reached the loop 2 ms
  before the app recorded the press. Why the operator stopped is not recorded.
- The two-robot runs used the 0.103 m ball radius (orange profile); the last run 0.089 m (purple).
- `013426Z` (17:34) is a **sim** run. The run folders do not record which of these runs the audience saw.

**Network at the demo (robot).** The owner's TP-Link router, 5 GHz name `TP-Link_03CC_5G`; laptop and both robots
on it, control direct on the LAN (blue 192.168.1.111, red 192.168.1.36). Both robots rejoined it by themselves after
a power cycle (checked 19:08 and 20:12). Idle measurement before the demo (laptop to robots, 10 Hz pings,
18:55-19:05): median 5 ms, loss under 1 %, but each robot had a reply gap over 0.25 s about 5-6 times a minute and
red had one 5.5 s silence; laptop to router was clean. Caveat: agents ran Wi-Fi scans on the robots during that
measurement, and a scan takes the radio off its channel, so part of it was self-inflicted. On red, auto-join is off
for two saved networks (`TP-Link_03CC` on 2.4 GHz, whose saved login fails, and `TP-Link_7951`, a stranger's
router); the profiles are still there. eduroam and Stanford Visitor were not used.

## Floor history (robot; blue = `mts`, red = `pupper-red`)

| Day | Result |
|---|---|
| **Dec 3** (demo day) | Home, 15:15, `20261203T231544Z`: red alone against the owner on foot, red scored twice; a `NO CAMERA` pause was resumed and a goal during it counted; red lost all power at 199 s (hard cut upstream of the Pi, cause unknown), the match paused `RED NO LINK` 5 s later. Home, 16:15-16:20, six runs with both robots: two free kicks ran to `done` and missed (`the kick did not move the ball`), three were abandoned (`Blue: not seen`), one 82 s match was ended at red 1-0; loss 0 %, RTT p95 13 ms. CODA, 19:13-20:46: the table above |
| **Dec 2** (both robots, preset `play`, phone on USB, AWDL off, field 3.25 × 2.87 m, purple ball) | Ten matches. Link loss 0 %, RTT p95 ~12 ms once the laptop's Wi-Fi was fixed (147-383 ms before). No falls in the last three matches; earlier tilts up to 35.7° (`080141Z`) came from gait changes, braking and turning in the fast gait. Last match `105229Z`: full 300 s, **blue 1-0**, max tilt 18.4°, but the ball sat by a fence 88 % of the time (the attacker pinned it ~80 s twice). `090914Z`: 0-0, every push into the keeper. `083907Z`: a dead ball pressed between the two robots for 60 s. Faults: red failed to start (the Pi clock jumped); red's software stand gave up after one 3 s lookup and ~15 E-STOP presses did nothing (no bridge yet) |
| Dec 1 night | Laptop Wi-Fi stalls (0.4 s every 0.5 s) traced to macOS AWDL; turned off, guard daemon installed ([mac-setup](notes/mac-setup.md)). Raised corner tags and a fit to the measured field; goal counting from the ball track matches the video |
| **Nov 30** (both robots) | First two-robot matches: `20261201T005034Z` full 90 s, **red 1-0**. Two others ended in falls (red rolled over turning in goal; blue at a raised `max_vx`, low battery) |
| Nov 28 | Red cloned from mts. IMU driver **v5** on both. Blue in goal against Shrish: **10 of 12** and **6 of 10** saves |
| Nov 27 | Speed ladder: `max_vx` 1.0 / 1.2 clean, **1.4 fell**. Solo dribble 3/3. Goalie against Shrish 14/18. Show flow against Shrish **blue 5-1**. False IMU tilt fixed ([RCA](notes/rca-20261127-tilt.md)); a corner ball walked into the fence and **tipped** |
| Nov 24-25 | Homing, link E-STOP, dead-man, goto within 7 cm, `ballcal`, `rollcal`, dribble 6/6 solo |

Run folders from before Dec 1 night were deleted on purpose (disk space); the rest at the wrap-up (Dec 4).

## What works

### Seen on the robots

| Capability | Verified by |
|---|---|
| Two robots in one match: Coach (one attacks, one defends), anti-ram, goals counted, full time | **robot** Nov 30, Dec 2, Dec 3 (`041821Z`, full time) |
| Homing, stand, gentle lie-down, link E-STOP, dead-man, goto, Get up on the stand | **robot** Nov 24 - Dec 2 |
| Signed UDP link, 50 Hz bridge, 0.25 s dead-man, fallen cutoff at 45°, E-STOP latched until Get up / Ready | **robot** + **device-free**. Dec 3 `042135Z`: E-STOP ALL mid-match, both robots legs off within 0.1 s, score kept |
| `play` shaping: `max_vx` 0.8, accel 0.6 / decel 1.0, `max_alat` 0.6, gait commitment, fast-gait gate, no sideways in the fast gait, one dribble speed law | **robot** Dec 2 (last three matches: no falls, max tilt 9.7-18.4°), Dec 3 (table above) |
| Striker aims away from the keeper (`aim_open_m`); keeper sweeps a dead ball at its mouth (`gk_sweep_v`) | **robot** Dec 2 `105229Z` (one match) |
| Free kick before the first kickoff (`free_kick` blue in the `play` / `gallop` presets): one robot keeps goal, the other kicks a hand-placed ball with the leg-kick policy (`9c841f26`); the kicker takes the kick pose while the ball is placed, **KICK** fires the clip, **END FREE KICK** goes to the kickoff; a free-kick goal does not count in the score | **robot** Dec 3: blue, right paw, goals at CODA (`031353Z`, `041821Z`; in `041821Z` blue then played the match on its walker); in `041723Z` the app abandoned the kick and the bridge switched back to the walker. Not seen on a robot: red as kicker, the left paw, P while armed. Also **device-free** (unit tests, the bridge loop on fake ROS) and **sim** (the whole flow). Course approval for the policy is not recorded |
| A link drop under 5 s holds that robot at zero and the match plays on; 5 s without the link pauses it (`LINK_PAUSE_S`) | **robot** Dec 3: `041821Z` (four drops, no pause), `20261203T231544Z` (pause 5.0 s after `NO LINK`). **device-free** |
| Match pauses and their rules: no playing robot seen for 3 s pauses (`NO CAMERA`), Resume continues; a goal during a pause from play counts; E-STOP ALL pauses and keeps the score; a pause nobody resumes ends the match after 3 min | **robot** Dec 3 (`20261203T231544Z`, `042135Z`, `043713Z`). **device-free** + **sim** |
| No celebration after a goal (`celebrate_style` none): both stop, then walk to the kickoff spots | **robot** Dec 3 (every goal in the run folders: phase `goal` 2 s, then `kickoff`) |
| IMU driver v5 and `imu-level` on both robots. Blue's stored correction was re-measured Dec 3 16:10 after its battery ran empty (the sensor's own error had gone and the old correction made Ready fail) | **robot** Nov 28; blue Dec 3: `imu-level check` 0.17° on the stand |
| Phone camera on its USB cable, AWDL off with the guard daemon: link RTT p95 ~12 ms at home | **robot** Dec 2 |
| Pi clock jumps do not break start / ready deadlines (`/proc/uptime` clock) | **robot** Dec 2 |
| Field from corner tags, `ballcal`, `rollcal`, `robotcal`; run logs, presets, `fc.ctl` | **robot** + **device-free** |
| Bridge start crash fixed (395ecea): a bridge started while the app is sending links up | **robot** Dec 2 (Tej: both linked) |
| The app selects the phone's 0.5× lens itself | **robot** Dec 2 (Tej: switched at once) |
| Wi-Fi power save off on a robot keeps the link usable (with it on: 187 / 323 ms to the router) | **robot** Dec 2, by hand (Tej) |

### Built Dec 2-3, not measured on the floor

All of it is in the demo release and was staged on both robots. "Not measured" means no run folder or note records
the floor check; the checks are in [RUNBOOK "Untested on the floor"](RUNBOOK.md#untested-on-the-floor-state-at-the-demo-dec-3).

| Capability | Verified by |
|---|---|
| **Fence play.** The body is an oriented footprint near fences (`body_half_w` 0.12, `body_half_l` 0.17, `body_margin` 0.02 m; guesses, never measured with a ruler). The dribble ramps from its own plan, not from a command a guard already trimmed. Guards assume only the braking the shaping delivers | **device-free**: replay of `105229Z`: push 20° into the fence (logged 35-45°), forward 0.37-0.39 m/s (logged 0.00-0.03). **sim** (footprint only, 30 matches): would-tip 79 → 38, fence contacts 194 → 115, goals 21 → 27 |
| **Fence rules.** A ball on our own end fence is pushed away from our mouth. A corner ball = touching both fences, latched until it moves 0.15 m, left to the referee. Never a push more than 60° into a fence | **device-free**: `105229Z` replay corner holds 14 → 2; own-end set piece: ball into our mouth area 36 → 0 of 60 |
| **Goal mouth.** A ball on the attacked end fence beside a post is pushed along the fence toward the mouth (`end_along` 1); close to the mouth the aim is at most 45° off straight-in (`aim_cone_deg`) | **device-free** (geometry tests). **robot**, partly: Dec 3 `20261203T231544Z`, red against the owner on foot, cleared post balls; not tried against a second robot |
| **Weaker keeper in open play**: reacts 0.6 s late (`gk_lag_s`) and holds the middle until the ball is 1.54 m from its goal, fully on the ball's line at 0.7 m (`gk_commit` 0.7). Live-settable | **device-free** (brain test). In the preset for every Dec 3 match; its effect on goals was not measured |
| **Defender stands still**: the position hold and the heading deadband each have two thresholds, so the command no longer flips on and off at rest | **device-free** (tests reproduce the Dec 2 logged pattern); **sim** (10 matches, 4 seeds): defender goal-side 83 → 84 %, turn jerk 0.32 → 0.25 |
| **Dribble line mode**: one turn threshold (no weak 0.15 rad/s bursts from tag noise) | **device-free** |
| **Blind-at-goal hold ignores a late whole frame** (912ee42, from Tej) | **device-free**; log replay: Dec 2 holds 3.0 % → 2.3 % of near-goal ticks |
| **Shot** (`shot_vx`): through the ball at trot speed near the goal. **Off** in the presets | **sim** only |
| **Gait mode** (`gait_mode`): auto (default), trot, or gallop (preset `gallop`) | trot / gallop **sim** only. **robot** for auto only: Dec 3 `20261203T231544Z`, 9 fast bursts in 123 s of play, 8 cut short ([DEMO](DEMO.md#c-design-decisions-left-open)) |
| **A dead bridge UDP receiver exits the bridge** (code 1, `[bridge] FATAL` in `bridge.log`; the card says `Bridge stopped: ...`) | **device-free** (real bridge process on fake ROS; Docker ROS tests) |
| **Bridge state save off the control thread** (a worker writes the once-a-second replay state). Dec 2: blue stood ~5 s mid-dribble with `MUX LOST ... mux_stalled`; the save was the prime suspect, not proven | **device-free** (process test: 1 s writes, worst loop gap < 0.5 s). Whether the stalls are gone was not checked on a robot |
| **Ready**: the software stand retries through ROS discovery (~10 s), then says "nothing moved, press Ready again"; one missed status answer reads "unknown", not a fault | **device-free** (fcctl tests in Docker). Ready passed on both robots Dec 3; the retry path itself was not observed |
| **E-STOP with no bridge**: with no bridge acks, or a Home / Ready / Get up in flight, the app also runs `fcctl.sh estop` over ssh (latch, cancel the Ready, legs off or stop homing). A press the bridge does not confirm in ~1 s also goes over ssh. Otherwise the card says "NOT CONFIRMED, press again" | **device-free** (Docker: fcctl and ROS E-STOP tests) |
| **Get up / Ready stay E-STOPPED when the controllers do not answer**; every failed Get up / Ready before the confirmed legs-off keeps the latch | **device-free** (the shell lines against a fake controller list; the full-command tests need Linux) |
| **Timeouts**: the Pi always times out before the laptop (ready / getup 300 s, down 150 s) | **device-free** |
| **Start-up finds the robots**: `fc/run.sh camera` resolves each robot's address itself; the link then sends to the best address that answers and moves back when a better one returns (`FC_LINK_PROBE=0` = one address) | **device-free** (fake socket and resolver) + a live lookup of both robots Dec 2. At CODA the runs used the robots' router addresses, not the home ones in `robots.json`; how they were entered is not recorded |
| **Wi-Fi power save**: `fcctl.sh ready` turns it off at every start; `status` and the card report it. The permanent setting (`provision.sh --apply-os`) was never applied | **device-free** (Docker fcctl tests) |
| **Robot Wi-Fi commands** (`fc/run.sh net ...` → `robot/net.sh`): status, add, prefer, join, up, forget | **robot** Dec 3: status, join and prefer put both robots on the owner's router. **device-free** (fake NetworkManager tests) for the rest |
| **eduroam login** (`net add eduroam --eap ...`) | **device-free** only; never run on a robot. Stanford needs `--ca-cert` ([RUNBOOK Network](RUNBOOK.md#network)); the PEAP + MSCHAPv2 defaults are an untested guess |
| **Camera**: a reopening phone gets 15 s of frozen warm-up frames before a restart; the 1× lens (`--lens main`) with an automatic re-fit when the lens changes | **device-free** (the 1× switch answered on this Mac; no picture or fit on it) |
| **Ball pick**: covers the shaded rim (`FC_BALL_WIDEN=0` off), refuses the other saved ball's colour, the active profile sets the radius | **device-free**; replay on 9 Dec 2 frames: 1 candidate each |
| **One operator screen** (`/`): STOP ALL / E-STOP ALL, the field, Start / Pause-Resume / Restart / End, a robot strip and a Camera card; buttons only, Space and Esc the only keys. STOP ALL stays clickable over "App not reachable" | **device-free** + **sim** (clicked through at 1440×900 and 1280×800; JS and app tests). The Dec 3 floor runs were driven by this release; which buttons were pressed is not recorded |
| **One match at a time**: Start, tests, free play and a preset load are refused mid-match; Restart and End ask; Reset is refused while paused | **device-free** + **sim** |

## Robot 2 (`red`, tag 11)

Cloned from mts on Nov 28 ([PROVISION.md](robot/provision/PROVISION.md#path-a-clone-mts-used-nov-28)); played Nov 30,
Dec 2 and Dec 3. Not recorded as done: its own DualSense (R3), `robotcal red`, a rigid tag mount, a working
touchscreen cable. Its back-right motor fidgets (never checked). It lost all power once mid-match (Dec 3 15:19).

## Known limits

- **Fence balls near a corner and at a post** (code trace, not floor-checked): a ball on a fence within ~0.3-0.5 m
  of a corner has no reachable push; the attacker circles or presses it. Attacker and keeper can pin a ball at a
  post; nothing detects "no progress". The referee frees these.
- **Turning at a fence** is not guarded: the guard caps translation only, and a robot turning on the spot at 0.14 m
  can swing a body corner (reach ~0.21 m) into the fence.
- **The link at CODA was bursty**: RTT p95 142-262 ms in the matches against ~13 ms at home, with drops of a few
  seconds. A regular 15-second pattern of 50-135 ms delays on red's Wi-Fi has no known cause.
- **E-STOP over ssh** depends on Wi-Fi and takes seconds; once a robot stands, the UDP E-STOP and R3 are the fast
  stops.
- **`net.sh join` has no way back**: if the login fails the robot stays off every network until NetworkManager
  picks another one (Dec 3: red was off for about 5 minutes after one bad join).
- **Batteries** drain fast (blue 44 % → 0 % in ~30 min, Nov 30). A full power loss can make the stored IMU
  correction stale ([DEMO failures](DEMO.md#failures-and-recoveries)).
- **Keeper speed**: the walker's backward cap of 0.3 m/s limits saves ([walker-backward](notes/walker-backward.md)).
- **Goals**: the target was ≥ 2 per game. The two-robot matches on record that reached full time ended 1-0
  (Nov 30, Dec 2 `105229Z`, Dec 3 `041821Z`).

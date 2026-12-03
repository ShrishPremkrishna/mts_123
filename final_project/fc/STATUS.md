# Pupper FC status

**As of Thu Dec 3, 2026, demo day (last floor session on this laptop Dec 2, ~03:00 local; the Dec 3 changes below have not run on a robot).** Update this page when a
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
All of it is on fc-v1. The robot side changed on Dec 3 (bridge exit, power save, eduroam login in `net.sh`, the bridge's state save on its own thread, Get up / Ready staying latched without a controller answer): **both robots restaged Dec 3 ~14:45 at `ca99460`**
(`sha_check` MATCH on both, 50 files; the new bridge and `fcctl.sh` compile on each Pi; no Ready run yet). The app picks up the rest on its next start.

| Change | Verified by |
|---|---|
| **Fence play, one root cause** (`105229Z`): the brain modelled the robot as a 0.18 m circle kept 0.2 m off the fence, which forced a 40–45° push into the fence for a ball on it; the fence guard then cut the push, and the dribble ramped from that cut command, so the trims compounded to ~0.02 m/s. Fixes: the body is an **oriented footprint** near fences (`body_half_w` 0.12, `body_half_l` 0.17, `body_margin` 0.02 m, conservative until measured: walking along a fence needs its half-width, facing it its half-length); the **dribble ramps from its own plan** (guards still trim the output; `_smooth` still limits real acceleration); guards assume only the braking the shaping delivers | **device-free**: replay of `105229Z` t 90–100 / 24–34 s: push 20° into the fence (was 35–45°), forward 0.37–0.39 m/s (logged 0.00–0.03). **sim** (footprint only, 30 matches): would-tip 79 → 38, fence contacts 194 → 115, goals 21 → 27 |
| **Fence rules**: a ball on our own end fence is pushed away from our mouth (was toward it); a corner ball = touching both fences, latched until it moves 0.15 m (was a 0.32 m box that flipped 11× in 70 s); never a push more than 60° into a fence. **Deleted**: the fence back-off (`wall_room_*`), the bank shot, the stuck-escape (`_unstick`, dead since the crawl), `corner_vmax`; `wall_along_deg` is a constant | **device-free**: `105229Z` replay corner holds 14 → 2; own-end set piece: ball into our mouth area 36 → 0 of 60 |
| **Shot** (`shot_vx`): through the ball at trot speed near the goal; the re-strike loop near the keeper fixed. **Off** in the presets | **sim** only |
| **Gait mode** (`gait_mode`, default auto = unchanged): trot or gallop; preset `gallop` | **sim** only (DEMO test 13) |
| **Bridge start crash, and a dead receiver now fails loudly**: 8e47eaf's UDP thread called `legs_off_now` before it was defined, so a bridge started while the app was sending died silently on its first packet ("READY RAN, NO LINK"; found by Tej Dec 2, fixed 395ecea). Since 6ac5b2a a dead receiver exits the bridge (code 1, `[bridge] FATAL` in `bridge.log`, the card says `Bridge stopped: ...`) | **robot** (395ecea, Tej Dec 2: both linked). Exit path **device-free** (real bridge process with a fake ROS: the 8e47eaf ordering exits 1; Docker ROS tests). Not staged yet |
| **Ready**: the software stand retries through ROS discovery (10 s budget per lookup, ~10 s of retries, then "nothing moved, press Ready again"); no 180 s gamepad wait; one missed status answer reads "unknown", not a fault | **device-free** (fcctl tests in Docker, 70 passed) |
| **E-STOP with no bridge**: for a robot with no bridge acks or a Home / Ready / Get up in flight, the app also runs `fcctl.sh estop` over ssh: latch, cancel the Ready, legs off via the bridge if one runs, else stop homing or switch the legs off and confirm. The card says "NOT CONFIRMED, press again" otherwise. Over ssh it takes seconds, not ms | **device-free** (Docker: fcctl + ROS e-stop tests). First floor check: E-STOP mid-stand, robot on the stand |
| **Timeouts**: the Pi always times out before the laptop (ready / getup 300 s, down 150 s); IMU first-sample wait +8 s; bridge R3 retries only once the service is found, ack says `legs_off` | **device-free** |
| **No hand commands**: `fc/run.sh camera` resolves each robot's address itself (venue `auto`); ssh accepts a robot's key at a new address (a changed key still fails); the app's ssh never rides a shared connection (`ssh -O exit` no longer needed) | **device-free** + a live lookup of both robots Dec 2 |
| **Camera reconnect**: a reopening phone that shows frozen warm-up frames gets 15 s, not 1 s | **device-free** |
| **One operator screen** (`/`): top bar with STOP ALL / E-STOP ALL; field; game column Start / Pause-Resume / Restart / End, Who plays, match length; robot strip (state, battery always, link, tilt, seen, last error, every action visible, It fell → Get-up steps) and Camera card. No Home screen, drawer, More, modes strip, robot-camera tiles; no match keys (Space / Esc only). Every press shows Sending / Sent at once (was: nothing until the next poll) | **device-free** + **sim**: the whole flow clicked through at 1440×900 and 1280×800 (Start, Pause, Restart, It fell, Get up, Resume, End); UI tests. Real ssh timing and battery display not seen |
| **Match controls**: one match at a time (K / Start, tests, free play, preset load refused mid-match; Restart asks); Reset refused while paused; a playing robot's link drop or no robot seen 3 s pauses the match (`114551Z` ran to full time with both links lost); a goal during a pause from play counts | **device-free** (tests) + **sim** |
<<<<<<< HEAD
| **Link finds a working address** (469a5c3): each robot's packets go to the best of --udp-host, robots.json udp_host, mDNS, ssh host, Tailscale that answered in 2.5 s (and every better one, so it moves back when a better address answers); with none, all get the same packet until one acks; acks are matched by their signed robot name, so one robot's stale address cannot block the other (Dec 2: a Tailscale fallback with Tailscale off got 0 acks for a whole start). `FC_LINK_PROBE=0` = one address | **device-free** (fake socket + resolver; bridge drops the duplicates) |
| **eduroam login on the robots**: `net add eduroam --eap <user> --domain stanford.edu` saves a WPA-Enterprise profile (password over ssh stdin into a root-only keyfile; the robot checks the server's certificate name and CA); a failed join names the certificate or says the login was refused; `net forget` deletes it; venue `eduroam` controls over Tailscale | **device-free** (fake NetworkManager tests). Not staged, never tried on eduroam |
| **Wi-Fi power save off** (7f297c6): provision drop-in for every profile, Ready turns it off, status and the card report it (Dec 2: on on both, 187 / 323 ms to the router) | **robot** by hand (Tej, Dec 2). Repo side **device-free** (Docker fcctl tests). Not staged yet |
| **Phone 0.5× lens chosen by the app** (085bd07, Tej; private AVFoundation call, never raises, `FC_CAM_LENS=0` off); `run.sh` reads platform markers and starts offline (be07acc) | **robot** (Tej, Dec 2: switched at once); API checked on this Mac Dec 3 |
| **Blind-at-goal hold ignores a late whole frame** (912ee42, from Tej) | **device-free**; log replay: Dec 2 holds 3.0 % → 2.3 % of near-goal ticks (Tej's laptop 24 % → 0.9 %) |
| **Ball pick**: covers the shaded rim (62c3ae7, `FC_BALL_WIDEN=0` off), refuses the other saved ball's colour, the active profile sets the radius at start (9d4dea9); Tej's orange range in the orange profile | **device-free**; replay on 9 Dec 2 frames: 1 candidate each, ≤ 3 px added outside the ball |
| **Defender shuffle and turn twitches** (Dec 3 audit): the position hold switched on and off at one threshold, the robot came to rest on it and the command flipped (0.02, 0.017, 0) ↔ 0 on alternate ticks (`090914Z` 37–47, `105229Z` 89–120 bursts a match, **robot** logs); the jockey's 10° heading deadband started and dropped minimum-wz turns (34 bursts ≤ 0.3 s in 243 s). Now two thresholds each: the hold starts at `hold_vmin` and runs to inside `hold_db_m`; the jockey turns above 10° and lets go below 5°, the 1v1 keeper uses `goto_db_deg` | **device-free** (tests reproduce the logged pattern); sim (10 matches, 4 seeds): defender goal-side 83 → 84 %, turn jerk 0.32 → 0.25; not on a robot |
| **Link blips do not pause the match** (owner Dec 3: no hair trigger): no ack for 1 s still holds that robot at zero; the match pauses only after 5 s without its link (`LINK_PAUSE_S`), once per drop; a shorter drop plays on by itself. A READY robot whose bridge still acks stays READY when one status ssh fails (it refused Start until Check) | **device-free** |
| **Operator screen** (Dec 3 audit, clicked through in the dry-run app): no status on hover (while it ran the big button vanished and E-stop moved into its place); E-stop keeps the right end of the card row; a double click on Pause / Resume / Go now is one press; a refusal's reason stays 6 s; no key names for keys this screen does not have; after the operator's E-STOP the big button is **Get up** (card BLUE STOPPED with the Get-up steps), Stack off beside it for the stand path (owner Dec 3: a re-home does not fit the show window) | **device-free** (browser click-through, JS tests) |
| **Bridge: the once-a-second state save no longer runs on the control thread** (Dec 3 audits). Dec 2 `060045Z`, `064507Z`: blue stood ~5 s mid-dribble, `MUX LOST … mux_stalled` ×4, `no IMU message for 642 ms`, acks still flowing; the durable save (two fsyncs on the SD card) is the prime suspect, not proven. A worker thread writes the newest state; exit waits for it, then saves once more. `r3` latency read copies its table first | **device-free** (process test: 1 s writes, worst loop gap < 0.5 s; fails on the old bridge). **Not on the robots until restaged** (U27) |
| **Get up / Ready stay E-STOPPED when the controllers do not answer** (Dec 3 audits): "no answer" was read as "legs off", the latch was already archived, and one press could end READY on a limp robot. Legs off now needs a real answer; a re-arm that ends early puts the latch back ("still E-STOPPED, press Get up / Ready again") | **device-free** (the exact shell lines run against a fake controller list; the full-command tests need Linux and did not run here). **Needs restaging** (U28) |
| **E-STOP delivery** (Dec 3 audits): a press the bridge does not confirm goes over ssh after ~1 s (before: 3 s of UDP only when the bridge had just died); an old unconfirmed press is no longer resent during a later Get up (it dropped the robot at the end of the stand); an ssh result confirms only its own press; `fc.ctl` waits on the op's seq, so a fallback host does not abort it | **device-free** (U29) |
| **Operator screen, second pass** (Dec 3 audits): STOP ALL / E-STOP ALL stay clickable above the "App not reachable" overlay, which now shows after two failed polls or a hung app (2 s) and says only what is known; Pause / Resume / Go now have their own slots and ignore a click for 0.5 s after the button changed by itself; a failed Home / Ready keeps its message (no automatic Check over it); Lie down asks first; a link lost while paused no longer re-pauses the first Resume; **celebration off** (`celebrate_style` none: its retreat could fail and still spin unguarded) | **device-free** (JS and app tests; not clicked in a browser) (U30, U31) |
| **Goal mouth** (owner Dec 3): a ball on the attacked end fence beside the post is pushed along the fence toward the mouth (`end_along_deg` 15, the side-fence rule; before: aimed straight, 41–74° into the fence); close to the mouth the aim is at most 45° off straight-in (`aim_cone_deg`; before: a ball by a post was aimed at the far side, along the goal line into the keeper). Both 0 = off = the old aim. A ball on our own end fence is still pushed away from the mouth to the corner, where both robots stand off for the referee | **device-free** (geometry tests only; no sim tuning). First floor use decides: U32, U33 |
| **Dribble line mode: one turn threshold** (`_head_db` drops its latch when the law's own turn is 0; before: wz 0.15 ↔ 0 each time tag noise crossed 7°, 2–4 weak bursts a minute on Dec 2) | **device-free** (U34) |
=======
| **Free kick** (Dec 2-3; on in the `play` / `gallop` presets: `free_kick` blue; base default off): before the first kickoff of Pupper vs Pupper, one robot keeps goal and the other kicks a hand-placed ball with the leg-kick policy (`9c841f26`). Goal: the kicker gets the first ball. No goal: the goalie gets it (the first kickoff ball goes 40 cm toward the winner). The free-kick goal does not count in the score. Robot side (Dec 3): the course student slot runs the kick policy (stack `--kick on`; Home adds it while a free kick is set) and the bridge `KickPlay` (signed `kick` request, switch, clip, switch back; every stop covers it). Staged on both robots Dec 2 4:20 pm PT (sha_check MATCH, 50 files; kick overlay dry build OK on both) | **device-free**: unit tests; the bridge main loop on fake ROS (E-STOP, R3, abort, park, IMU lie-down, laptop loss, refused switch back); packets and acks through the real link and bridge code. **sim**: the whole flow on the operator screen. In the sim the keeper wins 70–90 % with the defaults (its body covers ~0.54 m of the 1.27 m mouth). Never run on a robot; course approval for the policy not recorded |
>>>>>>> 5aaae3e (fc free kick (squash of tej/fc-live-free-kick over tej/fc-floor-dec2))

## Robot 2 (`red`, tag 11)

Cloned from mts Nov 28 ([PROVISION.md](robot/provision/PROVISION.md#path-a-clone-mts-used-nov-28)); played Nov 30
and Dec 2. Still missing: its own DualSense (R3), `robotcal red`, a rigid tag mount, a working touchscreen cable; its
back-right motor fidgets (joint-data check pending).

## Known limits

- **Fence play**: the fixes above are device-free only. The body footprint is a guess until measured.
- **Fence balls near a corner and at a post** (Dec 3 code trace, not floor-checked): a ball on a fence within ~0.3–0.5 m
  of a corner has no reachable push (the attacker circles or presses, no clean hold; the corner latch is a 5 cm box),
  and every side-fence push ends there. Attacker + keeper can pin a ball at a post; nothing detects "no progress"
  (Dec 3: `end_along_deg` and `aim_cone_deg` change the striker's aim there, untested; no rule yet moves the keeper
  off a dead ball).
  The fence guard counts on sideways speed the shaping removes above vx 0.5. For now the referee frees these.
- **Goals**: 1–0 in the last 300 s match; target ≥ 2 per game.
- **Turning at a fence** is not guarded: the guard caps translation only, and a robot turning on the spot at 0.14 m
  can swing a body corner (reach ~0.21 m) into the fence.
- **E-STOP over ssh** depends on Wi-Fi and takes seconds; once a robot stands, the UDP E-STOP and R3 are the fast stops.
- **Batteries**: drain fast (blue 44 % → 0 % in ~30 min Nov 30).
- **Keeper speed**: the walker's backward cap 0.3 m/s limits saves ([walker-backward](notes/walker-backward.md)).
- **Venue networking** is untested at CODA; eduroam (likely) is untested on the robots and its server name/CA for Stanford is unconfirmed (RUNBOOK U21). Wired Ethernet for the laptop is the robust option.

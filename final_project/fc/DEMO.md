# Pupper FC demo: the plan as run, and open threads

The demo ran on Thu Dec 3, 2026 at CODA (Stanford); the release is tag `demo-2026-12-03`. What happened and how it
was verified: [STATUS.md "Demo day"](STATUS.md#demo-day-dec-3-2026-coda). This page keeps the plan the demo ran to
and the **one open-threads list**: everything left undone, for whoever picks the project up. Floor procedure:
[RUNBOOK.md](RUNBOOK.md).

## The show: a 1v1 exhibition match

Two Puppers play a short, watchable game. Nobody drives. The operator runs everything from the one screen at `/`
([README "Screens"](README.md#screens--the-operator-screen-ops-test-bench)); the screen shows what each robot sees
and why.

1. **Before the slot**: both robots READY (Home on the stand, Ready on the floor), field fitted, ball colour picked.
2. **Start** (Pupper vs Pupper). With `free_kick` set, a **free kick** comes first: one robot keeps goal, the other
   kicks a hand-placed ball with its paw (KICK, then END FREE KICK). Its goal does not count; the winner gets the
   first ball.
3. **Kickoff**: after the free kick the robots walk to the 25 % / 75 % lines, the referee puts the ball on the
   centre spot, a big **3-2-1**, play. (With no free kick, Start counts down and plays from where everything stands.)
4. **Match** (length set on the screen; 120 s and 300 s on Dec 3): the Coach gives one robot the ball and the other
   the defence (goal-side shadow or keeper).
5. **Goal**: both stop for 2 s, walk back to their spots, the referee re-spots the ball, 3-2-1. **Go now** starts
   play if the flow waits on a misread ball. **Space** stops everything at once.
6. **Full time**: end card (score, time played).

What the show was meant to prove: **nobody is driving** (hands visible), **glass box** (target, path, task on
screen), **it adapts** (ball moved → re-plan), **it fails safe** (cover a tag: it stops).

**Target: ≥ 2 goals per game**, judged on the floor. Result: [STATUS "Known limits"](STATUS.md#known-limits).

## Owner decisions that shaped it

- **Slot: 5 minutes.** ~30 s of introduction, then the game. Everything is set up before the slot; Shrish starts the
  game from the screen, projected, and talks while the robots play.
- **Roles:** Shrish presents and runs the laptop; friends referee (ball, push-offs, gamepad R3s).
- **Speed:** `play` at `max_vx` 0.8. Keeper `goalie_vmax` 0.45.
- **Stops:** E-STOP ALL pauses and keeps the score. The referee pushes a fence or corner ball off after ~3 s.
- **Fallback:** a film of a good 1v1, then a one-Pupper game (Who plays → one robot, a person plays the ball).
- **Network order:** the owner's TP-Link router → Stanford Visitor (automatic sign-in) → Tailscale. No watchdog on
  the robots: plain NetworkManager priorities plus `fc/run.sh net up <name>` by hand. The demo ran on the router.
- **No freeze (Dec 2):** keep improving up to the demo, conservatively, always with a working version; new behaviour
  lands off by default or replaces a broken mechanism.
- **Free kick (Dec 3):** tried on the floor twice, kept, on in the `play` / `gallop` presets.

<a id="open-threads-to-dec-3"></a>
## Open threads (future work)

The one authoritative list. Nothing here is scheduled. Close an item by deleting it (and update STATUS when a
capability changes). Per-change floor checks: [RUNBOOK "Untested on the floor"](RUNBOOK.md#untested-on-the-floor-state-at-the-demo-dec-3).

### (a) Floor tests with no recorded result

The numbers are stable: other docs cite them as "DEMO test N". "Not recorded" = no run folder or note shows it.

| # | Test | Pass | State at the demo |
|---|---|---|---|
| 0 | **Red's own DualSense**: pair it on red ([RUNBOOK](RUNBOOK.md#red-still-to-do)) | R3 drops red, not blue | Not recorded |
| 1 | **Stability**: Pupper vs Pupper at `play` 0.8, fresh batteries, 10 min total | 0 falls; `tilt20_frac` under 0.5 % of moving time | Not run as a test. Dec 3 CODA matches: no fall, `tilt20_frac` 0 |
| 2 | **Setup drill**: cold power-on → Home all → Ready all, timed | Both READY in ≤ 8 min, twice | Not recorded |
| 3 | **Get up** after a real fall (on its belly) | Works 3 of 3; time noted | Not recorded |
| 4 | **One-robot game**: Who plays → one robot, Start, a person plays the ball | Runs to its end card; a hidden tag for 3 s pauses it (Resume) | **robot** Dec 3, partly: red alone (`20261203T231544Z`) and blue alone (`20261204T043713Z`); the pause and one Resume are in the logs; neither run reached its end card |
| 5 | **Keeper against close dribbles**: red in goal, 20 shots | No fall; saves counted | Not recorded |
| 7 | **Battery endurance**, per pack | Minutes of stand + play from full to the 25 % warning | Not recorded |
| 8 | **Network at the venue** | Both robots on the LAN; RTT p95 ≤ 120 ms; Space, Esc and R3 stop each robot | **robot** Dec 3: both on the LAN and E-STOP ALL worked; RTT p95 was 142-262 ms in the matches (not met); R3 not recorded |
| 9 | **Network fallbacks**: Visitor (`net up visitor`); router internet unplugged / Tailscale off | Visitor: both robots online with no hand sign-in. Tailscale off: Home, Ready, Battery still work; a rebooted robot rejoins by itself | Rejoin after a power cycle: **robot** Dec 3 (twice). The rest: not run |
| 10 | **Camera on USB** for a full session | No app restart; one unplug / replug recovers by itself | Not recorded |
| 11 | **Red**: `ctl robotcal red`, east / west step test | Red tracked; heading bias < 5° both ways | Not recorded |
| 12 | **Full show ×5** with operator and referee | ≥ 2 goals in 3 of 5; every phase runs; no restart | Not run |
| 13 | **Gait mode** ([RUNBOOK](RUNBOOK.md#gait-mode-optional)): blue alone, `gait_mode` trot, then preset `gallop`, 3 min each | Trot: no command ≥ 0.45. Gallop: 0 falls, `tilt20_frac` < 0.5 %, no overrun of the ball | Not run; the demo used auto |
| 14 | **E-STOP mid-stand** (robot on the stand): Ready, E-STOP during the stand; then E-STOP during Home | Ready is cancelled and never stands; card says legs off / stack stopped; Ready afterwards re-arms | Not recorded |
| 15 | **Fence play**: Pupper vs Pupper 5 min, ball placed on each side fence and an own end fence | No attacker parked at a fence ball > 3 s; no body pressed into the fence; corner balls left for the referee | Not run as a test |
| 16 | **Measure the body** (ruler): half-width with the legs at stance, half-length nose to centre | Put them in `brain.py` TUNE `body_half_w` / `body_half_l` | Not done: still the guesses 0.12 / 0.17 m |
| 17 | **One screen, by buttons only**: Home all → Ready all → Start → Pause → Resume → Restart → It fell → Get up → Resume → End | Every step from a visible button; nothing clipped on the projector | Not recorded |
| 18 | **Dec 3 fixes, one at a time** (RUNBOOK U14-U20) | Each row's Pass | See the RUNBOOK table |
| 19 | **Free kick** ([RUNBOOK](RUNBOOK.md#free-kick-optional)): each robot as kicker, 3 kicks each; once press P while the kicker is in the kick pose | The kick plays at once, the walker is back within ~10 s, no fall; P pauses and the kicker stands back up without kicking; the result banner is right | **robot** Dec 3, partly: blue, right paw, two goals at CODA. Not recorded: red as kicker, P in the kick pose |
| 20 | **IMU check, both robots, at the venue**: `fcctl.sh imu-level check` after Home on the stand, and after any battery swap that followed a full power loss | ≤ 2° on the stand; Ready then passes its own rest check (limit 6°) | Blue 0.17° at home on Dec 3 after its re-level; at CODA not recorded |

### (b) Hardware and network

1. **Red**: its own DualSense, `robotcal red`, a rigid tag mount (red's flexes), the touchscreen cable; its
   back-right motor fidgets (never checked).
2. **Red lost all power mid-match** (Dec 3 15:19, run `20261203T231544Z` at 199.4 s; **robot**): face screen black
   within one video frame, Pi journal cut with no shutdown lines, bridge healthy to the last write, pack read 100 %
   afterwards. A hard cut upstream of the Pi. Not known: a loose pack contact or the pack's own protection under
   load. Check: on the stand, press and wiggle the pack; if the screen blinks, it is the contact.
3. **Red's Wi-Fi**: a regular 15-second pattern of 50-135 ms delays, cause unknown. Two saved networks on red have
   auto-join off but are still saved (`TP-Link_03CC` on 2.4 GHz, whose login fails, and `TP-Link_7951`).
4. **Robots' Wi-Fi power save, permanent**: `provision.sh --apply-os` on each robot (the owner types the hostname)
   writes the NetworkManager drop-in. Never applied; Ready turns power save off at every start instead.
5. **eduroam** was never used. The login needs Stanford's private CA (`--ca-cert`), the PEAP + MSCHAPv2 defaults are
   untested, and `net.sh join` has no way back after a failed login ([RUNBOOK Network](RUNBOOK.md#network), U21).
6. **Field**: a straight fence (the home one is bent), rigid tag mounts, a rigid wired overhead camera mount.
7. **Second laptop**: it cannot drive the robots without `config/link.key` and the ssh config; neither is in git.

### (c) Design decisions left open

1. **Gait** (`gait_mode`): the demo ran auto. Sim: gallop is fast only a few % of the time on this field; trot costs
   little in goals. **Robot**, Dec 3 `20261203T231544Z` (red against the owner on foot, auto, 123 s of play): 9 fast
   bursts, 7.8 s in all, about 1.9 m further than trot would have gone; 8 of the 9 were cut short: the burst starts
   while carrying, the ball leaves the nose and the robot must brake, then turn on the spot (18.8 s of the 123 s).
   The evidence says trot; one two-robot match in trot would decide.
2. **Keeper strength**: `gk_commit` 0.7 and `gk_lag_s` 0.6 were tuned in the sim; their effect on the floor is not
   recorded. Too weak: `gk_commit` toward 1, `gk_lag_s` toward 0.35. Too strong: `gk_commit` 0.5, then `gk_lag_s`
   0.8. Both are live settings, no restage.
3. **Shot** (`shot_vx`, off): leave off unless a floor run shows it scores without stalling at the keeper.
4. **Fence ball near a corner**: a ball on a side fence within ~0.3-0.5 m of a corner has no reachable push stage.
   Option: treat "no reachable stage" as a corner ball (a clean hold, a bigger referee zone); needs a sim pass.
5. **Ball dead at a post, keeper beside it** (Tej's Dec 2 logs: the longest stall, ~12 s): the keeper could clear a
   dead ball near its own goal from the goal side (extend `gk_sweep`). Needs floor evidence that it still happens.
   Details: [notes/tej-dec2.md](notes/tej-dec2.md) section 6.
6. **Free kick**: the leg-kick policy has no recorded course approval.

### (d) Software

1. **Tests.** `test_fcctl.py` and `test_estop_ros.py` (86 tests: the fcctl lock and the real-ROS E-STOP) need Linux
   and run only in Docker; they were not run on demo day though both files had changed.
   `test_estop_ros.py::test_imu_freeze_lies_down_then_legs_off_and_latches` fails ~3 in 5 in Docker (latch file not
   written within the wait), cause unknown. Tests timed by the wall clock fail under CPU load and pass alone:
   `test_app.py::test_deadman_pipeline_in_sim`, `test_app.py::test_flow_match_kickoff_pause_touch_variant`,
   `test_bridge_process.py::test_the_dec2_ordering_now_exits_loudly_instead_of_going_deaf`, and the camera
   reconnect, recorder frame count, rollcal and two eye tests. Fix: drive them from a frame counter.
2. **One source of truth** (Dec 2 architecture audit):
   - **Settings**: `brain.DEFAULTS` are not what runs (`play.json` overrides them) and `app.PARAM_FALLBACKS` is a
     stale second copy. Fold `play` into the defaults, one table per module with `(default, lo, hi)`; delete
     `PARAM_FALLBACKS`, `play.json` and `gallop.json` (gallop = `set gait_mode=gallop`); keep `slow.json`.
   - **Commands**: `/action` and `/robot` skip the op checks; `/robot` from `/ops` in sim reaches the real robot
     (`App.robot_op` has no sim guard). Move `fc.ctl` onto `/api/op`, keep only the Space / Esc fallback, retire
     `ui/index.html`.
   - **Match rules**: one `App.match_refusal(action)` that both the op's `when` and the handler call.
   - **Site calibration**: one git-ignored `config/site/` over tracked defaults the app never writes.
   - **app.py**: cut out whole blocks (robot ops over ssh, step / deadman analysis, HTTP); no redesign.
3. **Operator screen**: a robot left standing without a link (Ready failed, e.g. `imu`) is HOMED and its card
   offers only Stack off, not Lie down keeping the stack (`fc.ctl down <robot> --keep-stack`). There is no way to
   correct the score by hand.
4. **E-STOP log wording**: an operator E-STOP whose ack arrives before the app records the press is first logged as
   `E-STOP <robot> (robot: link)` and the pause as `<ROBOT> DOWN` (Dec 3 `042135Z`). The stop itself is right.
5. **Robot side**: `fcctl getup` always cycles the walker; the bridge does not ramp after its own ttl zero;
   `fcctl ready` is not detached from ssh (a ≥ 20 s stall mid-Ready can leave a robot standing without a bridge:
   E-STOP, Get up); a bumped gamepad stick outranks the laptop at the mux (check `mux.log`).
6. **Link tuning, untouched for lack of floor evidence**: `ttl_s` 0.25 may be shorter than a bad network's gaps
   (raise to 0.4-0.5 if `no acks 0.x s` lines appear often); `act_lag_s` 0.15 was measured on the home LAN; an
   E-STOP pressed into a Wi-Fi stall is resent over UDP for 3 s only (then it says NOT CONFIRMED: press again).
7. **Brain, from the Dec 3 audits** ([notes/audit-reply-codex.md](notes/audit-reply-codex.md),
   [notes/audit-reply-gemini.md](notes/audit-reply-gemini.md)): the celebration is off because its retreat can fail
   and still spin; the fence guard counts on sideways speed that `shape` removes in the fast gait, and ignores
   turning; the corner pocket (`corner_gap_m` 0.05: try 0.23 if a robot circles a ball near a corner); dribble
   sideways weave (period 1.2 s; try `dribble_k_vy` 2.0); a goal edit moves the end fence with the goal line.
8. **Lean on a ball between the robots** (`opp_push_v`, `opp_ball_gap_m`): added for a stall the dribble-ramp fix
   may have removed; if a fence-play test shows no jams with them at 0, delete them.
9. **Fit limits** (`eye_cal_max_px`, `eye_pose_max_px`, 6 px for the 0.5× lens): back toward 3-4 px once floor runs
   show the margin (Dec 1 night fit: 2.5 px).
10. **Not built, by decision**: jersey plate (tag-free tracking; parked at tag
    `archive/claude/pupper-fc-vision-localization-df6bff`), self-righting, a commentator. BCI was an exploration;
    its code is at tag `archive/codex/pupper-bci` and is not in this release.

11. **Found while commenting the code (Dec 3 wrap-up; read from source, none reproduced, none fixed).** Check
    each against the code before acting on it.
    - **Robot, E-STOP paths** (`robot/drive_bridge.py`, `robot/fcctl.sh`): the R3 legs-off action runs once per
      bridge process, so an already-latched bridge does not repeat it on a new stop and answers "R3 confirmed"
      from a sticky flag; `fcctl.sh estop` trusts that line. If the UDP thread trips the latch before R3 fires,
      the main loop can mark the latch saved without writing the latch file. `fcctl.sh walk` activates the walker
      with no `--confirm`, latch check or tilt gate. Two early exits in `ready` (tilt gate, just-homed) skip the
      re-latch. `stop` / `down` stop the parked bridge before the lie-down is confirmed.
    - **Robot, IMU** (`robot/imu_health.py`, `robot/drive_bridge.py`): before the first IMU sample the level is
      "warn" forever, and an exception in the health summary reads "unknown"; neither holds or lies down, so
      only `ready`'s gates catch an IMU topic that never delivers. `robot/readiness.py` `phase()` has no latch
      input: a latched robot with live controllers reads "ready" (only `estopped` shows the latch).
    - **Robot, other**: `imu/i2c_recover.sh` has no trap (an interrupted run leaves the I2C pins as plain GPIO);
      `camstream.py` binds every interface with no authentication; `net.sh join` has no way back (see (b) 5).
    - **App** (`app.py`, `play.py`, `runlog.py`, `ctl.py`): `robot_op`'s "op still running" check is not under
      the lock; the first-ball hold in `play.py` is unreachable (`MatchFlow.hold` is only ever None) though the
      screen still reads it; a Reset during a free-kick result leaves the ball spot at the centre, unlike END
      FREE KICK; the run-log writer thread dies on a disk error and `finish()` can then hang; `ctl` waits less
      than the app for `down` (120 s vs 150) and `getup` (150 s vs 300) and can report "no end" early.
    - **Operator screen** (`ui/kit/kit.js`, `ui/index.html`): `post()` and the test bench's `poll()` have no
      timeout, so a hung app freezes a press on "Sending…"; Enter on a focused STOP ALL button inside an open
      question answers the question's first choice; a disabled button's tooltip (its reason) is hidden by
      `pointer-events:none`. Unused: `kit/feeds.js`, `icon()`, `prompt()`, several `ui.css` classes.
    - **Tools**: `tools/eye_bench.py` wraps `Eye._calibrate`, which no longer exists (its default mode raises);
      `tools/free_kick_u5.py` is an earlier stand-alone runner nothing calls; venues `visitor`, `tailscale` and
      `eduroam` in `config/venues.json` still list the 2.4 GHz router name ahead of the 5 GHz one.

## Failures and recoveries

| Event | Action | Line for the audience |
|---|---|---|
| Fall | The fallen cutoff (or R3, or **It fell** on the card) drops it; the match pauses, score kept. On its belly or feet: **Get up** (no homing), then **Resume**. On its side: set it on its belly first; or **Resume without** it | "It cut its own motors." |
| `imu_bad` / tracking lost | The app already zeroed it. Wait 3 s, the referee checks the tag | "It lost sight of itself, so it stopped." |
| Ball pinned on a fence or in a corner ~3 s / robots tangled | The referee pushes it toward the middle | "Referee touch." |
| App crash | The bridge stops the robot within 0.25 s; one relaunch (< 10 s), else the film | "Laptop goes quiet, robot stops." |
| Ready fails: `IMU reads N deg at rest` (blue, Dec 3, after an empty battery; can recur after any full power loss) | Lie down, robot level on the stand, legs off, **Home**; an agent runs `fcctl.sh imu-level` over ssh (10 s, keeps the old file) and `fcctl.sh stop`; **Home** again, floor, **Ready**. About 3 min. Never `--skip-imu-check` | - |
| E-STOP not confirmed | Press again; R3; lift and tilt it | - |
| Paused match nobody resumes | Ends itself after 3 min (summary and video kept) | - |

Never debug on stage. Never press Start twice to hide a fault.

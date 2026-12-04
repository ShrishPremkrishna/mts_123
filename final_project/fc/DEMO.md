# Pupper FC demo plan (Thu Dec 3, 2026)

Updated Dec 2 night. Current state: [STATUS.md](STATUS.md), [HANDOFF.md](HANDOFF.md). Floor
procedure: [RUNBOOK.md](RUNBOOK.md). On stage the robot **shoots by running through the ball**: no kick policy.

## The show: a 1v1 exhibition match

Two Puppers play a short, watchable game. Nobody drives; the Play screen shows what each robot sees and why. The
operator drives the whole show from the UI (robot cards, modes strip, keys).

1. **Warm-up (W)** while Shrish talks: each robot trots, circles, shuffles and spins at its kickoff spot. **W** again:
   both walk to their spots facing the field.
2. **Kickoff (K)**: robots on the 25 % / 75 % lines, referee puts the ball on the centre spot, big **3-2-1**, play.
3. **Match** (length set on the tile), the Coach assigning tasks (one on the ball, the other shadows goal-side or keeps goal).
4. **Goal**: the scorer spins; both walk back to their spots; referee re-spots the ball; 3-2-1. **P** starts play if
   the flow waits on a misread ball or spot, or a halted robot near the other's spot blocks the kickoff. **Space** stops
   everything at once.
5. Full time: end card (score, time played, referee touches).

**Target: ≥ 2 goals per game**, judged on the floor. Floor: one robot vs Shrish 5–1 (Nov 27); two robots 1–0 (Nov 30,
1 of 3 matches reached full time).
Robots wear their AprilTags as jerseys (blue 10, red 11).

What the show must prove: **nobody is driving** (hands visible), **glass box** (target, path, task on screen),
**it adapts** (ball moved → re-plan), **it fails safe** (cover a tag: it stops; referee touches counted on screen).

**Decided (owner):** `play` speed `max_vx` 0.8 for now. E-STOP all pauses and keeps the score. The referee pushes a
fence/corner ball off after ~3 s (counted as a touch). The demo runs from the UI only. Network order: CODA router →
Stanford Visitor (automatic sign-in) → owner's TP-Link → Tailscale, as automatic as possible; simplify networking only
after using it at CODA. Deferred until after Dec 3: one command surface instead of two, status/latch consolidation,
retiring `/ops`, jersey plate, kick, self-righting.

**Decided Dec 1 (owner):**
- **Slot: 5 min.** ~30 s of introduction/walk-on music, then the game. Everything is set up (robots READY, field
  fitted) before the spotlight shifts; Shrish starts the game from the UI, projected, and talks about the project while
  the robots play. Match length: set per tile on the modes strip (owner's call).
- **Fallback:** if a robot doesn't work, switch to a film of a good 1v1 (a video file opened full screen), then a
  one-Pupper game (Human vs Pupper tile, a referee playing the ball). The film must be recorded in rehearsal.
- **Roles:** Shrish presents and runs the laptop; friends referee (ball, stick, push-offs after ~3 s, gamepad R3s).
- **Keeper speed:** `goalie_vmax` 0.45 kept.
- **BCI:** Shrish brings the headset and works to get it to demo condition Dec 2 (exploration, below).
- **Network watchdog:** decide after the CODA rehearsal.
- **No freeze (owner, Dec 2):** keep pushing to the demo, conservatively, always with a working version; a change gets
  a floor run before it is trusted on stage. New behaviour lands off by default or replaces a broken mechanism.

## Calendar

- **Wed Dec 2 night (now)**: fence fixes, stand retry and E-STOP over ssh built and staged (STATUS "NOT
  floor-tested"). Charge every battery overnight.
- **Thu Dec 3 before CODA**: tests 14–16 below, then the full show; record the fallback 1v1 film if none yet.
- **Thu Dec 3**: two warm-up goals at CODA, then the demo. Never upgrade on the day.

## Open threads to Dec 3

The one authoritative list. Close an item by deleting it here (and updating STATUS when a capability changes).
Untested changes to check on first use, with troubleshooting: [RUNBOOK "Untested on the floor"](RUNBOOK.md#untested-on-the-floor-built-dec-2-night-check-on-first-use).

### (a) Physical tests (Shrish operates; how: [RUNBOOK](RUNBOOK.md))

| # | Test | Pass |
|---|---|---|
| 0 | **Red's own DualSense** (safety prerequisite for two-robot play): pair it on red (RUNBOOK "Red, still to do") | R3 drops red, not blue |
| 1 | **Stability**: Pupper vs Pupper at `play` 0.8, fresh batteries, 10 min total | 0 falls; `tilt20_frac` (tilt > 20°) under 0.5 % of moving time; `vx_rev_per_min` and `vx_rev_useless` recorded (Dec 1 baseline 84/min) |
| 2 | **Setup drill**: cold power-on → **Home all** → **Ready all**, timed | Both READY in ≤ 8 min, twice; Home all / Ready all times noted |
| 3 | **Get up** after a real fall (on its belly), the card's **Get up** | Works 3 of 3; time noted |
| 4 | **One-robot game** (the fallback): Who plays → BLUE only, Start, a person plays the ball | Runs to its end card; a hidden tag for 3 s pauses it (Resume) |
| 5 | **Keeper vs close dribbles**: red in goal, 20 shots | No fall; saves counted (informs the keeper-speed decision) |
| 7 | **Battery endurance**, per pack | Minutes of stand + play from full to the 25 % warning; sets the swap plan |
| 8 | **Network: CODA rehearsal** (`net up coda`, then `fc/run.sh camera`) | Banner `(lan)` for both; RTT p95 ≤ 120 ms; Space, Esc and R3 stop each robot |
| 9 | **Network fallbacks**: Visitor (`net up visitor`); then router internet unplugged / Tailscale off | Visitor: both robots online with no hand sign-in. Tailscale off: Home, Ready, Battery still work (mDNS fallback); a rebooted robot rejoins by itself |
| 10 | **Camera on USB** for a full session | No app restart; one unplug/replug recovers by itself |
| 11 | **Red**: `ctl robotcal red`, east/west step test | Red tracked; heading bias < 5° both ways |
| 12 | **Full show ×5** with operator and referee | ≥ 2 goals in 3 of 5; every phase runs; no restart |
| 14 | **E-STOP mid-stand** (robot on the stand): Ready, press E-STOP during the stand; then E-STOP during Home | Ready is cancelled and never stands; card says legs off / stack stopped; Ready afterwards re-arms |
| 15 | **Fence play** (Dec 2 fixes): Pupper vs Pupper 5 min, ball placed on each side fence and an own end fence | No attacker parked at a fence ball > 3 s; ball moves along the fence; no body pressed into the fence; corner balls left for the referee |
| 16 | **Measure the body** (ruler): half-width with the legs at stance, half-length nose to centre | Put them in `brain.py` TUNE `body_half_w` / `body_half_l` (now 0.12 / 0.17 m guesses) |
| 17 | **One screen, by buttons only** (new Dec 2): Home all → Ready all → Start → Pause → Resume → Restart → It fell (on a robot standing still) → Get up → Resume → End | Every step from a visible button; nothing clipped on the projector; note anything confusing |
| 18 | **Dec 3 fixes, one at a time** (RUNBOOK U14-U20; restage both robots first, owner's OK): lens at start, Pick colour on the still ball, Ready on both, one match | Each row's Pass; a failing one is switched off alone (its switch / commit in the row) |
| 13 | **Gait mode** (optional, after 1 passes; [RUNBOOK](RUNBOOK.md#gait-mode-optional)): blue alone, `gait_mode` trot, then preset `gallop`, 3 min each | Trot: no command ≥ 0.45. Gallop: 0 falls, `tilt20_frac` < 0.5 %, gait crossings ≤ 4/min, no overrun of the ball after a fast run; decide the show's mode (c) |
| 19 | **Free kick** (on in the `play` preset, `free_kick` blue; [RUNBOOK](RUNBOOK.md#free-kick-optional)). First: course approval for the leg-kick policy, stage both robots, set Free kick before Home all. Then Pupper vs Pupper with each robot as kicker, 3 kicks each; once press P while the kicker is in the kick pose | Each kick: the kicker takes the kick pose while the ball is placed, KICK plays at once, the walker is back within ~10 s, no fall; P pauses and the kicker stands back up on its walker without kicking; the result banner matches what happened (goal / saved / no goal); the winner goes to the ball first |
| 20 | **IMU check, both robots, at CODA** (owner Dec 3; blue's correction went stale today after an empty battery): after **Home** on the stand an agent runs `fcctl.sh imu-level check` on each over ssh; again after any battery swap that followed a full power loss | ≤ 2° on the stand (blue 0.17° after its re-level); Ready then passes its own rest check (limit 6°) |

### (b) Hardware, field, venue (Shrish)

1. Corner tags fixed on their raised mounts (0.311 m, `eye_field_tag_height`), angled so the camera sees them; field size per [HANDOFF ground truth](HANDOFF.md#ground-truth-owner-dec-1-night--wins-over-any-other-doc-note-or-sim) / `config/field.json`.
2. Rigid tag mounts on both robots (red's flexes; ≥ 15 cm, colour other than blue's).
3. Straight fence, goals, bigger field (the current fence is bent).
4. Red's touchscreen cable (nice to have).
5. Spare batteries and a charging plan (count packs; fresh pair right before the slot; both stands to re-home after a swap).
6. Rigid wired overhead camera mount (phone on a data cable straight into the Mac, not the hub) + lighting check under CODA lights (`ballcal`).
7. **CODA Wi-Fi: the owner's TP-Link router by its 5 GHz name `TP-Link_03CC_5G`** (venue `coda`); both robots are on
   it (Dec 3 18:40). Left: the laptop on it too, then judge the bursty link in play; Stanford Visitor / eduroam if it
   stutters (RUNBOOK [Network](RUNBOOK.md#network)).
   Backup: **eduroam** (if the personal router fails in the room). Test with one robot (RUNBOOK U21): login
   saved with `net add eduroam --eap ...`, control over Tailscale; pass = no NO LINK pause and `Link` p95 ≤ 120 ms
   over a few minutes of driving, then one short two-robot match. After the demo: `net forget eduroam` on both and
   change the SUNet password (it sits in a root-only file on each robot; anyone with ssh + sudo there can read it).
8. Projector check (adapter; Play screen readable at its resolution).
9. Transport list: 2 robots, 2 stands, 2 gamepads, goals, fence, tags, spare balls, stick, tape, chargers, TP-Link + Ethernet adapter.
10. Laptop: wall power, enough ports. Config backup (Dec 2): `~/fc-config-backup-20261202` holds everything but `link.key`; site calibration is in git. Still to copy somewhere safe: `config/link.key` and the ssh config (a second laptop cannot drive the robots without them).
11. **Red lost all power mid-match** (Dec 3 15:19, run `231544Z` at 199.4 s; **robot**): face screen black within one video
    frame, Pi journal cut with no shutdown lines, bridge healthy to the last write, pack read 100 % afterwards. A hard cut
    upstream of the Pi, not Wi-Fi, software or a protective stop. Not known: loose pack contact or the pack's own
    protection under load. Check: on the stand, press and wiggle the pack; if the screen blinks, it is the contact.

### (c) Decisions (owner)

Settled Dec 1 (see "Decided Dec 1" above). Still open:
1. **Network watchdog** on the robots ("network works but unusable" → switch): Dec 3 audit recommends **no** for the
   show: plain NetworkManager priorities plus the manual `net up <name>`; a link gap now pauses a match only after 5 s.
2. **Gait for the show** (`gait_mode`): auto (today, default), trot (safest), or gallop, after test 13. Sim: gallop is
   fast only a few % of the time on this field, so it buys little speed; trot costs little in goals.
   **Robot**, Dec 3 `231544Z` (red against the owner on foot, auto, 123 s of play): 9 fast bursts, 7.8 s in all, about 1.9 m further than
   trot would have gone; 8 of the 9 were cut short ("forced", 0.03-1.6 s) the burst starts while carrying,
   the ball leaves the nose (knocked ahead, or taken by the owner) and the robot must brake, then turn on the spot
   (18.8 s of the 123 s) to line up again.
   Evidence says trot; one two-robot match in trot decides.
3. **Shot** (`shot_vx`, off): leave off unless a floor run shows it scores without stalling at the keeper.
4. **Which ball for the show**: purple (active, 0.089 m) or orange (Tej's Dec 2 range, 0.103 m). Switch with Ball on
   the camera card, then Pick colour on the still ball under the show lights.
5. **Keeper strength** (owner Dec 3: still too good): play / gallop now have `gk_lag_s` 0.6 (reacts later, was
   0.35) and `gk_commit` 0.7 (commits later: slides over between 1.54 m and 0.7 m, was 2.2 m and 1.0 m). Not on the
   floor yet: judge by goals at CODA. Too weak: `gk_commit` toward 1, `gk_lag_s` toward 0.35. Still too strong:
   `gk_commit` 0.5, then `gk_lag_s` 0.8. Both are settings in the UI, no restage.
6. **Fence ball near a corner** (Dec 3 audit, code trace): a ball on a side fence within ~0.3-0.5 m of a corner has
   no reachable push stage; the attacker circles or presses it and only the 5 cm corner box makes it stand off.
   Today: the referee moves those balls. Option: treat "no reachable stage" as a corner ball (a clean hold, bigger
   referee zone); needs the owner's yes and a sim pass.
7. **Free kick in the show** (Tej): owner Dec 3: on the floor twice, keeping it. fc-v1 has Tej's operator-paced
   version (`tej/fc-v1-free-kick` 2aa01ea: the kicker arms while the ball is placed, KICK, END FREE KICK, the goalie
   starts out of position) plus three review changes (KICK is a button with no key, arming capped at 3 tries, dead
   countdown stage removed). On in the `play` / `gallop` presets (`free_kick` blue). **Restage both robots first**
   (the bridge changed), and set it before Home all (Home loads the kick policy).

### (d) Explorations

1. **BCI**: Shrish has the headset and aims for demo condition on Dec 2; earlier code preserved at tag
   `archive/codex/pupper-bci`. It must not touch the robots' control path during the match unless rehearsed.

### (e) Operator familiarity

1. **The one screen until second nature** (test 17): the game column (Start, Pause / Resume, Restart, End, Who
   plays), the robot strip (big button per state, It fell, Lie down, Stack off, E-stop), Fit field / Edit goals on
   the Camera card, Space / Esc. Known gap: a robot left standing without a link (Ready failed, e.g. `imu`) is HOMED
   and its card offers only Stack off, not Lie down keeping the stack (`fc.ctl down <robot> --keep-stack`).

### (f) Software, after floor evidence

1. **Fit limits** (`eye_cal_max_px`, `eye_pose_max_px` 6 px for the 0.5× lens): back toward 3–4 px once floor runs
   show the margin (Dec 1 night fit: 2.5 px).
2. **Robot side** (deferred to after Dec 3 unless needed): `fcctl getup` always cycles the walker; the bridge ramps
   after its own ttl zero, or reports it in acks.
3. **UI**: the one screen is built (Dec 2, test 17). Next from floor use: what the operator still misses.
4. **Lean on a ball between the robots** (`opp_push_v`, `opp_ball_gap_m`): added for a stall the Dec 2 dribble-ramp
   fix may have removed; if test 15 shows no jams with them at 0, delete them.
5. **One source of truth, after Dec 3** (Dec 2 architecture audit; nothing here is a demo risk today):
   - **Settings**: `brain.DEFAULTS` are not what runs (`play.json` overrides 21 keys; "base" still has the Dec 1
     regression values) and `app.PARAM_FALLBACKS` is a stale second copy (13 differ from params.json). Fold `play`
     into the defaults, one table per module with `(default, lo, hi)` so `LIMITS` is derived; delete
     `PARAM_FALLBACKS`, `play.json` and `gallop.json` (gallop = `set gait_mode=gallop`); keep `slow.json`.
   - **Commands**: `/action` and `/robot` skip the op checks (`/robot` from `/ops` in sim reaches the real robot and
     skips Ready's fresh-status check). Move ctl onto `/api/op` (add `robot.home`, `robotcal` ops), keep only the
     Space / Esc fallback, retire `ui/index.html`. Until then: don't use `/ops` on demo day.
   - **Match rules**: one `App.match_refusal(action)` that both the op's `when` and the handler call (Dec 2: the
     same check lived in up to three places and each entry point ran a different subset).
   - **Site calibration**: one git-ignored `config/site/` (eye_cal, field size + goal_edit, one ball file, robot
     colours) over tracked defaults the app never writes; Dec 2 the current values were committed instead.
   - **app.py**: cut out whole blocks (robot ops over ssh, step / deadman analysis + ShotCounter, HTTP); no redesign.
6. **Ball dead at a post, keeper beside it** (Tej's Dec 2 logs: the longest stall, ~12 s; also holds the attacker
   0.28-0.35 m off the keeper): the keeper clears a dead ball near its own goal approaching from the goal side (extend
   `gk_sweep`). Needs floor evidence that it still happens after the Dec 3 link and blind-goal fixes. Not Tej's spin
   clear (rejected: a 2 rad/s spin by the goal, 12 settings, and it skips this case on purpose); details: [notes/tej-dec2.md](notes/tej-dec2.md) section 6).
7. **Robots' power save, permanent**: `provision.sh --apply-os` on each robot (owner types the hostname) writes the
   NetworkManager drop-in; until then Ready turns power save off at every start.
8. **Flaky test**: `test_estop_ros.py::test_imu_freeze_lies_down_then_legs_off_and_latches` fails ~3 in 5 in Docker
   on the code before Dec 3 too (latch file not written within the wait); find why after the demo.
9. **Dec 3 audit, not changed** (each needs floor evidence first): `ttl_s` 0.25 is shorter than eduroam gaps may
   be (robot stops, then steps back to speed): raise to 0.4-0.5 from the bench if `no acks 0.x s` lines appear;
   `act_lag_s` 0.15 was measured on the LAN (over Tailscale add half the RTT); dribble sideways weave (period 1.2 s,
   `dribble_k_vy` 3.0 × loop delay, try 2.0); an E-STOP pressed into a Wi-Fi stall is resent for 3 s only (card says
   NOT CONFIRMED: press again); `fcctl ready` is not detached from ssh (a ≥ 20 s stall mid-Ready can leave a robot
   standing without a bridge: E-STOP, Get up); no way to correct the score by hand; a bumped gamepad stick outranks
   the laptop at the mux (check `mux.log`).
10. **Dec 3 second audit round** (Codex, Gemini; replies in [notes/audit-reply-codex.md](notes/audit-reply-codex.md),
   [notes/audit-reply-gemini.md](notes/audit-reply-gemini.md)), left open: the celebration (off: its retreat can
   fail and still spin; the step-in stops 5 mm short of its own test); the fence guard counts on sideways speed that
   `shape` removes in the fast gait, and ignores turning (trot avoids the first); the corner pocket (`corner_gap_m`
   0.05: try 0.23 from the bench if a robot circles a ball near a corner); a bridge-side ramp after its own ttl
   zero; the keeper standing at zero by a dead ball the Coach gave to a blocked attacker (item 6); a goal edit
   moves the end fence with the goal line; `App.robot_op` has no sim guard (`/ops` in sim reaches the real robot).
11. **Tests**: `--fast` (Dec 3, `final_project/conftest.py`) is the pre-push set; everything still runs without it.
   Open: `test_fcctl.py` and `test_estop_ros.py` (86 tests: the fcctl lock and the real-ROS E-STOP) need Linux and
   only run in Docker, not run Dec 3 though both files changed; six tests timed by the wall clock fail on a busy Mac
   (deadman speed, camera reconnect, recorder frame count, rollcal, two eye tests): drive them from a frame counter.

## Failures on stage

| Event | Action | Line |
|---|---|---|
| Fall | Fallen cutoff (or R3, or More → Mark fallen) drops it; the match pauses, score kept. On its belly or feet: **G** (Get up, no homing), then **P**. On its side: set it on its belly, then G; or P = Resume without it, or film | "It cut its own motors." |
| `imu_bad` / tracking lost | App already zeroed it. Wait 3 s, referee checks the tag | "It lost sight of itself, so it stopped." |
| Ball pinned on the fence or in a corner ~3 s / robots tangled | Referee pushes it off toward the middle (stick), touch +1 | "Referee touch, that's one." |
| App crash | Bridge stops the robot within 0.25 s; one relaunch (< 10 s), else film | "Laptop goes quiet, robot stops." |
| Ready fails: `IMU reads N deg at rest` (blue, Dec 3, after an empty battery; can recur after any full power loss) | Lie down, robot level on the stand, legs off, **Home**; an agent runs `fcctl.sh imu-level` over ssh (10 s, keeps the old file) and `fcctl.sh stop`; **Home** again, floor, **Ready**. About 3 min. Never `--skip-imu-check` | — |
| E-STOP not confirmed | R3 | — |
| Paused match nobody resumes | Ends itself after 3 min (summary + video kept) | — |

Never debug on stage. Never press Play twice to hide a fault.

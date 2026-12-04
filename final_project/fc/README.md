# fc: the Pupper FC laptop app

Pupper FC: two Pupper robots play 1v1 soccer, driven by this one laptop process from an overhead camera. This page is
the app's manual: commands, screens, bench tests, settings.

**Status: finished.** Demoed Dec 3, 2026; release tag `demo-2026-12-03`. New here: read [HANDOFF.md](HANDOFF.md)
first (the system and a map of every file). What works: [STATUS.md](STATUS.md). Running robots:
[RUNBOOK.md](RUNBOOK.md). Contract: [SPEC.md](SPEC.md). Pi side: [robot/README.md](robot/README.md).

Run everything from `final_project/`.

## Quickstart

**Simulation (no camera, no robots).** Needs Python 3.12 (`brew install python@3.12`, or `FC_PYTHON=/path/to/python3.12`).

```bash
fc/run.sh                     # makes/repairs <repo>/.venv-fc from requirements.txt, then serves http://127.0.0.1:8800/
../.venv-fc/bin/python -m fc.ctl test step vx=0.2 --wait     # from a 2nd shell: one sim test, prints its summary
../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests                       # pre-push set, ~1.5 min
../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests   # everything, ~5 min
```

Below, `python` means `../.venv-fc/bin/python` (macOS has no bare `python`; or `source ../.venv-fc/bin/activate`).

**Real robots** (once per laptop / robot; robot setup and stops: [robot/README.md](robot/README.md), floor steps: [RUNBOOK.md](RUNBOOK.md)):

1. `python -m fc.robot.keygen` writes the shared HMAC link key `config/link.key` (gitignored, never commit it).
   Every laptop that drives the same robots needs the same key: copy the file, or make a new one and re-stage.
2. `config/robots.json` lists this site's robots: `host` is an ssh alias in your `~/.ssh/config` (ours: `mts`,
   `pupper-red`), `udp_host` the Pi's LAN IP at home (changes per Wi-Fi), `tag` its AprilTag id. Elsewhere,
   `config/venues.json` + `--venue <name>` finds each robot's address (RUNBOOK [network](RUNBOOK.md#network)).
3. On a Pi set up per [robot/README.md](robot/README.md), `fc/robot/stage.sh <host>` copies `fc/robot` and the key
   (`bash fc/robot/sha_check.sh <host>` verifies).
4. `fc/run.sh camera` (or `--venue <name>`, or `--robots blue --udp-host blue=<LAN IP>` by hand). The first start fits `config/eye_cal.json` (per
   site, gitignored) from corner tags 0-3 on an empty field.

## Commands

```bash
fc/run.sh                                          # http://127.0.0.1:8800/: home (Play / Simulation / Test bench)
fc/run.sh camera [--venue coda]                    # resolves each robot's address (venue auto; --venue adds Wi-Fi checks); keeps the Mac awake
fc/run.sh net status|add|prefer|up|join|forget ... # both robots' Wi-Fi over ssh (RUNBOOK network)
python -m fc.app --source sim                      # what fc/run.sh runs, without the venv check

# camera, robots listed in config/robots.json (needs OpenCV: see requirements.txt)
python -m fc.app --source camera --robots blue     # live phone camera ("phone")
python -m fc.app --source camera --video synthetic --no-link --dry-run-ops   # offline rehearsal
python -m fc.app --source camera --video clip.mov  # or a folder of jpg/png

# drive a running app from a shell or an agent: terse output, exit 0 ok / 1 failed / 3 health stop / 4 paused
python -m fc.ctl status                            # one line per robot (--url, default http://127.0.0.1:8800)
python -m fc.ctl ops                               # every operation the app accepts, enabled now or why not
python -m fc.ctl op match.kickoff                  # run any one of them by name: op <name> k=v ... (JSON reply)
python -m fc.ctl test step vx=0.2 --wait           # also ready/down/estop/pi/preset/set/drive/stop/last/check/sleep: --help
python -m fc.ctl batch fc/sessions/S1.batch        # the Nov 24 first floor session as one batch (historical speeds); pauses wait for Enter
python -m fc.ctl preset play                       # the demo brain (or `slow` for the first motion after a change)
python -m fc.ctl show warmup [loops=N] [--wait]    # warm-up at the kickoff spots (W); again = walk to the spots and end
python -m fc.ctl show kickoff --wait               # K, then follow the match: 3-2-1, goals, full time (show watch / show go = P)
python -m fc.ctl set free_kick=toss                # a free kick before the first kickoff (off | blue | red | toss); then show kickoff
python -m fc.ctl rollcal --apply                   # roll the ball a few times: fits ball_decel (brain prediction), sets it live
python -m fc.ctl ballcal [X Y]                     # ball colour from the ball (or pixel X Y); --show; also Shift-click on /ops
python -m fc.ctl op ball.use profile=orange        # switch ball (purple/orange: colour + radius, live, saved; idle); on the screen: Camera card, Ball / Pick colour
```

Flags: `--port 8800`, `--host <LAN IP>` (UI from another device; default 127.0.0.1), `--camera NAME|INDEX`,
`--no-link` (compute commands, send nothing), `--dry-run-ops` (robot buttons print their ssh command),
`--udp-host blue=192.168.x.y` (control packets to the Pi's LAN address; overrides robots.json `udp_host`).

**Overhead camera: any camera, on a cable.** `--camera phone` (default) takes the first phone-looking camera (iPhone,
iPad, Android, Pixel, Galaxy, Camo, Iriun, DroidCam, EpocCam), else any non-built-in one. `--camera "<name>"`, an index
or a stream URL (`rtsp://…`, `http://…mjpg`) picks one exactly; `system_profiler SPCameraDataType` lists what macOS sees.
iPhone = Continuity Camera (the phone must be signed in to the Mac's Apple ID); Android 14+ = USB mode "Webcam" (a
plain UVC camera); any USB webcam works. **Use a USB cable**: on Nov 28 the iPhone streaming over Wi-Fi took this Mac's
router ping to p90 292 ms (max ~950 ms) and the robot link RTT to 1.4 s; on USB-C, p90 34–61 ms. The eye warns at
start (`WARNING: the phone camera is WIRELESS`) when a phone camera is connected but no phone is on USB.

Floor session: follow [RUNBOOK.md](RUNBOOK.md). Calibrations: `rollcal --apply` and `/params` edits are live only; to keep
a value, put it in `config/params.json` (`ball_decel` is global there) or a preset. `ballcal` saves to
`config/ball_color.json` (loaded at eye start). Field length/width come from the corner-tag calibration
(`field_from_camera`, default on; field.json is the fallback); with `eye_fit_measured_field` (on at this site) the fit
puts the tags on field.json's measured rectangle, so the two agree. Goal mouth and ball radius come from `config/field.json`.
The camera calibration (lens, camera pose, field size, floor-tag places) is fitted once from corner tags 0-3 on an
empty field and saved to `config/eye_cal.json` (per site, not in git; delete it to force a new fit at the next start).
A restart loads it: poses at once, no tags needed. Mid-match a moved fence tag is ignored ("tag N moved"); a moved
camera has its pose re-solved from >= 3 floor tags (lens and field kept), meanwhile `status.eye.cal.state` is
`suspect` (last pose kept). A full re-fit is `eye.recalibrate()`, idle only (see `fc/eye.py` module notes).

Live camera (Nov 28): capture runs in a child process that the eye watches. Frames stopped > 1 s, a frozen picture
> 1 s or a hung read -> the child is killed and a new one started (a new process sees the phone again; the old
in-process camera list went stale). The eye message says `camera reconnecting (N s): <why>` and, after
`camera back after N s`, the same calibration serves at once (`cal unverified` until floor tags confirm it; a camera
put back elsewhere gets its pose re-solved). The picture size stays the one the eye calibrated at (a camera back at
another size of the same aspect is scaled; another aspect is refused), and a camera chosen as `phone` is locked to
the device found first: a reconnect never takes another camera. `status.eye.camera` has state, device, reconnects,
last reason. Cost: ~1.4 ms receipt -> eye (p50) and ~1.1 ms eye CPU per 1080p frame (fake camera, Nov 28).
Camera permission: start `fc/run.sh camera` from Terminal (an app with Camera access). A refusal stops at once with
`macOS refused the camera ...` instead of retrying (each retry woke the phone). Old in-process grabber:
`fc/run.sh camera --capture inproc` (or `FC_CAPTURE=inproc`).

Tag mount per robot: `eye_tag_height`, `eye_tag_offset_x`, `eye_yaw_offset_deg` in `config/robots/<id>.json` win
over params.json (the default for a robot without its own value; blue's measured mount is in `robots/blue.json`).
The eye re-reads those files within ~1 s of an edit. Measuring a robot's heading bias: preset slow, robot facing
east, **Step** fwd 0.2 (or 1.0 at the play speed) and read `heading_bias_deg`; repeat facing west. Same sign both
ways = the mount: add the mean to that robot's `eye_yaw_offset_deg`; opposite signs = gait drift, leave it.

The app imports the real `fc.brain` and `fc.sim`; if either fails to import, the app does not start
(no fallback controller).

## Screens (`/` the operator screen, `/ops` test bench)

One look and one set of building blocks: [ui/kit/](ui/kit/) (`tokens.css` every colour/size/motion value,
`ui.css` one class per component, `kit.js` DOM helpers + the /state poller + the operations client,
`pitch.js` overhead renderer, `robots.js` robot/camera cards). No build step.

**`/`** (`ui/play.html`; `/play` and `/home` serve it too) is the only screen the show needs (owner Dec 2: one screen,
buttons not keys, no hidden menus). Everything is visible at 1280×800 and up, no scrolling:

- **Top bar**: Live / Simulation (Switch asks, then restarts the app in place; refused mid-match), Test bench (`/ops`),
  the scoreboard (score, clock, the phase in words), **STOP ALL** (Space) and **E-STOP ALL** (Esc). Those two keys
  always work, even over a dialog; they are the only keys the screen advertises.
- **Centre**: the field (camera or sim) with goal, countdown, paused and final overlays and the decision ticker.
- **Game column**: **Start** (`match.play_here`: countdown, then play from where the robots and ball are; place the
  ball yourself), **Pause / Resume** (one button), **Restart** (`match.restart`: asks, new match at 0-0), **End**
  (asks; the score so far is final). While a restart waits for the ball at rest, the Pause slot is **Go now** (`match.start_now`); in the free kick it is
  **KICK** (`match.kick`: a button with no key, the P key pauses there too), and **END FREE KICK** (`match.end_free_kick`) goes straight to the kickoff. Between matches: **Who plays** (both / one robot: the one-robot fallback game) and the match
  length; **Home all / Ready all** while a robot is at that step. Every button shows Sending / Sent / Not sent at once.
- **Robot strip**: one card per robot, one state from `play.robot_state` (UNKNOWN → Check; OFF → **Home**, on the
  stand; HOMED → **Ready**, on the floor, never homes; READY; DOWN → the Get-up steps; ERROR; BUSY with its step and
  elapsed seconds), battery always (% and age; red below 25 %; read every 90 s while idle, click to read now), link
  and RTT, tilt, whether the camera sees it, one instruction line, the last error. Visible buttons: the primary,
  **It fell** (a fall the app missed: pauses the match, then legs off like E-STOP with `fell=true`), Lie down /
  Stack off, E-stop. A fall (the robot's cutoff or It fell) or the operator's E-stop turns the card into numbered steps: stand it on its feet,
  **Get up** (no homing), then Resume. Questions only where a wrong press is unsafe or loses something (Home, Ready /
  Get up, Restart, End, stack off, the Live / Sim switch).
- **Camera card**: fps, calibrated or not, ball seen; **Fit field** (`eye.recalibrate`: field empty, 4 corner tags;
  a failed fit keeps the old calibration), field size, goals (Edit goals floats over the field; arrows nudge only
  while editing), the ball (profile, Pick colour, radius).

Kickoff walk, warm-up, Reset, the modes strip (Goalie / Offense), referee touches and match jobs are not on the screen;
their ops stay in the registry for `/ops` and `fc.ctl op`. **`/ops`** is the test bench (tests, params, presets,
every op). Its robot buttons post `/robot` directly and skip the op checks (in sim they still reach the real robot):
not for the show.
- **Rehearsal without robots**: `--source camera --video synthetic --no-link --dry-run-ops` gives each robot a
  pretend fcctl (phase starts `off`; Home homes, Ready stands and links, Get up / Lie down move it on, ~1 s per
  step), so Home → Ready → modes → E-stop → Get up can be clicked through end to end.

Every button is an operation in [ops.py](ops.py): `GET /api/ops` lists them (label, key, safety, typed
params), `POST /api/op {"op", "args"}` runs one (`{ok, op, ...}` or `{ok: false, code, error}`), and
Safety rules: `stop` / `estop` with bad or missing args act on every robot (with a warning), never a 400;
`robot.*` ops are unavailable in a sim without `--dry-run-ops`; `robot.ready` needs an fcctl phase at most
15 s old and `home=true` to home from phase `off`. Space / Esc are bound inline to `/action stop` / `estop`, so
they work even if `/api/ops` fails. `/state` carries `avail[op]` (enabled, reason, label, next args) and `play.robots[id].setup` (the robot's next
step). The UI, `fc.ctl op` and agents use the same list, so a key never does something different from its
button. `/state?lite=1` leaves out static config (`GET /api/config`). Nothing is shown as ready without
evidence: `ready` needs a green light and, on a real robot, fcctl phase `ready`. The overhead view draws the
predicted ball path (`ball_decel`, 3 s). A frozen camera feed shows CAMERA
PAUSED; observations go stale, so robots stop. STOP ends a match (end card); Pause keeps it. Goals count only in
the play phase. UI notes: [notes/ui-handoff.md](notes/ui-handoff.md).

**Stop vs E-STOP** (both screens). STOP (space) = zero speed to every robot; it stands still with its legs on.
E-STOP (Esc or the striped key-bar prompt = all robots; the robot card button = that robot) = `Link.estop`: a signed
burst of 5 `"estop": true` packets 20 ms apart (SPEC v1.1), then one e-stop packet per tick until an ack reports
`estopped` (at most 3 s; a press no ack confirms within 1 s also goes over ssh as `fcctl.sh estop`). The bridge does
the R3 action (legs off, damped drop) and latches. The app latches too
(`state.estop`): zero commands to that robot, its test ends `estop`/`estopped`, new tests are refused, the card says
BLUE STOPPED (DOWN, Get up) and a pitch banner `BLUE E-STOPPED: legs off, latched. Re-arm = Get up`. Never by time or acks: a Get up / Ready on that robot that
ends in phase `ready`, or a Home that ends `homed` (fcctl re-arms there too), and started after the e-stop clears it
(sim: "clear (sim)" stands in for Ready). An ack with `estopped: true` that the operator did not cause (fallen-robot
cutoff, another laptop) latches it the same way ("BLUE E-STOPPED by the robot (<why>)", card BLUE FELL), and so does an fcctl status saying the
legs are off (`homed`) while the app expected it standing ("legs off": the walker's own tilt cutoff, R3). A robot
latch also ends on an fcctl status asked after it that says stack `off` (reboot, battery swap: Home next) or standing
unlatched with acks that agree. A real robot that is e-stopped or link-less with a stale phase, or that tipped, gets a
background `fcctl status` so the card follows it. No confirming ack within 3 s: "E-STOP NOT CONFIRMED by the robot: use R3".
A `down` that exits 1 ("still standing", lie-down not confirmed) turns the light and a banner red: "use R3 or
support the robot". The app never passes `--force`.

Match flow (`play.py`, one `match` run with `flow`): **kickoff** (brain `role_mode=goto` to spots at
∓`kickoff_x_frac`·length, facing the other goal, at `play.WALK_VX` 0.35 under the fence and robot guards, like every
show walk; waits for both in position and the ball still at the
centre (a halted / hidden robot near the other's spot can hold it: P starts now); the sim referee re-centres the ball) → **countdown** (`countdown_s`, robots hold) → **play**
(clock runs only here; two playing robots: the brain's Coach assigns their tasks; jobs from the Play screen; a robot
occluded up to `opp_keep_s` 4 s stays in the plan but never attacks) → goal: **goal**
(`goal_pause_s`, robots hold, score + flash; with `celebrate_style` spin|wiggle instead **celebrate**: the scorer
turns on the spot for `celebrate_s` at `celebrate_wz`, after stepping inside the fence margin (`wall_margin_m`, else
0.28 m), the other robot holds or walks slowly to its spot per `celebrate_other`; in sim the robots keep their
places) → **restart** (play resumes once the ball is seen still,
`ball_settle_s` within `ball_rest_m`, anywhere in the field; `restart_mode=kickoff` walks back to the spots
instead) → … → **full_time** at `match_s`. Pause (P) ramps everyone to zero and freezes the clock; a playing robot that
falls or latches (E-STOP, It fell) pauses the match too (BLUE DOWN; every robot stops at once; Get up, then Resume, or
Resume without BLUE), and so does a playing robot without its link for 5 s (BLUE NO LINK; a shorter drop only holds that robot) or no playing robot seen for 3 s (NO
CAMERA). A goal that rolls in during a pause from play counts; Resume then goes to the after-goal restart. One match at a
time: Kickoff / Start, tests, free play and a preset load are refused while a match runs; only Restart and End (both
ask) or full time end it. Reset (walk to the kickoff spots) is refused while paused. A pause nobody resumes for `pause_end_s` (180 s; held
while a Get up / Ready runs) ends the match like End match (summary + video closed). A
robot the bridge halts (IMU/mux) is zeroed and bannered but the match goes on for the other one. Each
tick logs `m` (phase, score, clock, touches) and new ticker lines `tk` to `events.jsonl`. The show settings (90 s
`match_s`, 25/75 % kickoff spots, 3-2-1, no celebration, kickoff restarts) are plain params in `config/params.json`;
the show runs with whatever brain preset is loaded (`play`).

Free kick (`free_kick`: off (default) | blue | red | toss; two robots only; Kickoff, Start and Pupper vs Pupper, never
Restart): before the first kickoff the flow runs phase **free_kick** with stages walk → place → kick → result.
The goalie walks to a start spot on its goal line, `free_kick_keeper_y_m` (0.25) off the centre on the side away from
the aim, holds zero there, and plays `defend` (slow and late, `free_kick_keeper_*`) only once the ball has moved. The
kicker walks (goto, `WALK_VX`) to the spot that puts its `free_kick_foot` paw target (`play.PAW`, right
(0.258, −0.046) m in the body frame) on the ball spot `free_kick_dist_m` (0.9) in front of the goalie's goal line,
facing a point `free_kick_aim_m` (0.15) off the goal centre on `free_kick_aim_side` (foot: the kicking paw's side).
Place: the operator puts the ball at the paw; 1 s after it stops the kicker arms (kick request with `fire` false:
it switches into the kick pose and waits; an arming that ends is tried again, `FK_REARM_MAX` 3 times, then KICK does
the whole kick). Nothing starts by itself: the ball gate (`free_kick_place_tol_m` 0.06) is only shown. **KICK**
(`match.kick`) fires the clip at once; **Pause** (P) works in every stage and aborts an armed or running kick. Kick: the app
sends the kick request on the link (SPEC `kick` key; motion zero) until the flow stops asking; a request dropped while
the kick runs (pause, STOP, Reset) gets an abort. Result: **goal** (kicker team) → the kicker gets the first ball;
**saved** (keeper came within the radii + 0.12 m) / **missed** → the goalie gets it; **unclear** / **failed** /
**abandoned** → a normal kickoff. The result stays until **END FREE KICK** (`match.end_free_kick`, any stage: straight
to the kickoff; the first kickoff ball goes `free_kick_ball_m` toward the winner). A free-kick goal does not count in
the score. Flow JSON: `free_kick`,
`first_ball`; run log: one `{"type": "free_kick", ...}` event. The robot source refuses the start when the kicker (toss:
both robots) reports no `kick_ctl` in its bridge ack. Sim: the referee holds the ball off the field during the walk,
puts it at the paw, and `Sim` emulates the bridge kick (`kick_request` / `kick_status`, `leg_kick` with `sim_kick_v`
1.3 m/s and `sim_kick_dir_sd_deg` 3.0).

Show warm-up (`show.warmup`, W, `play.Warmup`, its own run `warmup`): the playing robots loop trot in place → small
circle → side shuffle → quick spin at their kickoff spots (app-made commands through `brain.shape`; walks back by the
brain's goto at `WALK_VX`). A move that would leave the field shrunk by `wall_margin_m` (else 0.28 m), stray 0.5 m from the spot
or come within 0.7 m of the other robot ends early (`recentres`). `loops=0` runs until W again; then both walk to
their spots facing the field and it ends `done`. Stop / E-stop / IMU / mux end it at once; K replaces it.

Recording: with the camera source and `record: 1`, every run writes `<run>/overhead.mp4` (clean frames,
`rec_fps`, ≤1280 px, real time; side thread, `summary.json` → `video`). Onboard feeds: optional
`cam_url` per robot in robots.json (MJPEG from `robot/camstream.py`; its host is replaced by the robot's resolved control address); a side thread per feed, served as
`/cam/<id>.jpg`; the card says "not connected" when it stalls. Feeds never touch the loop.

## Ops page (`/ops`)

UI: **space = stop all, Esc = E-STOP all, always** (per-robot E-STOP on each card). During a match both pause it and keep the score (after Esc: Get up each robot, then Resume); End match ends it. Pick a robot, press a test button; each run writes
`fc/runs/<UTC>-<test>/{params.json,events.jsonl,summary.json}` and shows in the Runs list.

| Test | What it does | Summary |
| --- | --- | --- |
| Go (`play`) | brain on every active robot with current params (two playing robots: the Coach assigns tasks) | stopped |
| `drive` | hold WASD (move) / QE (turn), scaled by `max_*`, ramped by `accel_*`; keys idle 0.4 s -> zero | — |
| `goto` | click a field point; the brain's own `role_mode=goto` (the play controller) | `pos_err_m`, `heading_err_deg`, `pass` (< 8 cm) |
| `step` | open loop: still 0.7 s, hold (vx, vy, wz) for `step_s`, zero for `step_settle_s` | `gain_lin`/`gain_wz` (actual / commanded), `latency_s` (fit), `onset_s`, `heading_bias_deg` (walk direction minus tag yaw), `lateral_m`, `yaw_drift_deg_per_m`, `pass` |
| `deadman` | walk at `deadman_vx` for `deadman_drive_s`, then send **nothing** for `deadman_mute_s` | `stop_time_s` (last packet -> at rest, from the camera; hinge fit), `coast_m`, `pass` (≤ 0.5 s). Sim emulates the bridge ttl |
| `push_ball` | `role_mode=attack` until a goal or `test_timeout_s` | `goal`/`own_goal`/`timeout`, `time_s` |
| `goalie` | `role_mode=defend`; in sim a new shot every `goalie_shot_s`; on camera shots come from the ball track (`shot_*` params) | `conceded`, `saved`, `shots` (camera also `missed`, `unclear`, `shot_log`) |
| `match` | both robots, `role_mode=auto`, for `match_s` | goals during the match |
| `sim_eval` | runs `python -m fc.sim_eval <args>` | output table |
| `autoplay` | hands-off solo demo loop (`play.AutoPlay`, op `autoplay.start`): attack the ball wherever it is, score, then bring the ball back to the centre spot slowly with the brain's goto (line up behind it, push at `reset_vx`), back off 0.4 m, attack again; `alternate` attacks the other goal each cycle (the reset leaves the robot behind the ball facing it). A ball left in a net / off the field / unseen shows "please roll it out" after 4 s and waits without a time-out; a ball it cannot get behind (wall, corner, goal line) is attacked toward the nearer goal, and if that fails too it asks for help. Args `minutes` (0 = until Stop), `alternate`, `reset` centre/none, `after_roll` centre/attack, `reset_vx`. Sim: goals leave the ball in the net (`sim_goal_bounce` = chance it bounces back) and a scripted person rolls it out 3 s after the banner | `goals`, `own_goals`, `cycles`, `time_per_goal_s` and `reset_s` (medians), `interventions`, `attack_timeouts`, `cycle_log` |

Every summary also has `preset` and `metrics` (`runlog.Metrics`): run time, loop overruns and per robot `seen_frac`,
`path_m`, `stale_stops`, `wz_reversals`, `fast_reversals` (< 1 s apart), `fast_rev_per_min`, `spin_frac`, `imu_worst`,
`sent`/`acked`/`loss`, `rtt_p95_ms`, `final` pose, and for chatter and tipping: `moving_s`, `vx_reversals`,
`vx_rev_per_min` (|vx| ≥ 0.05 both ways within 0.5 s, per moving minute), `vx_rev_useless` (share the robot never
followed), `tilt20_frac` (ack tilt > 20° share of moving time), `tilt_max_deg`. `fc.ctl` prints the last four. A step or deadman that loses the tag for `stale_stop_s` ends as `lost_tag`, one that
leaves the field as `edge`.

Output stage: every app-made command (drive, step, deadman, show moves, ordinary stops) goes through `brain.shape`
(the brain's clamp + `accel_*` / `decel_*` rate limit); after an override the app calls `Brain.sent` so the brain
ramps from what was really sent. Two stop classes, decided in `App._decide`: **instant** (zero at once, ramp memory
reset) = Space, Esc / E-STOP, Mark fallen, a halted robot (E-stop, `imu_bad`, `mux_lost`, rejoining), no link / link
back, a fall / E-STOP pause, step / deadman edge abort, mode switch, the tilt throttle; **ramped** (decel, ~0.7 s from
0.8) = full time / test end, countdown, goal, restart, P pause, benched, camera stale, brain stops (tag lost). Link
status `zeroed` (no ack for ttl + 0.1 s, or a bridge hold: the bridge already publishes zero) resets the ramp memory,
so the next command ramps up from standstill.

Stale pose: a robot whose observation is older than `stale_stop_s` gets zero (not in `drive`). The link clamps
`ttl_s` to 0.05–0.5 s (the bridge's `MAX_TTL`).

Robot health from the bridge acks: IMU `level: bad` -> zero to that robot, the test ends `imu_bad`;
`mux_ok: false` -> the same with `mux_lost`. New tests on that robot are refused until it clears. Link/IMU
health (`imu`, `hold`, `imu_hold`, `mux_ok`, auth, RTT, loss, bridge stats) and eye fps go to `events.jsonl`
at 2 Hz (`lk`, `eye` records), with the full brain debug dict every tick.

Params: one dict, `app.PARAM_FALLBACKS` < `brain.DEFAULTS` (the ~13 brain settings that matter, listed in the
brain.py doc; every other brain number is a fixed constant in `brain.TUNE`) < `sim.SIM_DEFAULTS` (sim source) <
params.json; every key is editable live, unknown keys are rejected, strings are checked against `CHOICES`; limits
are enforced (speed ceilings vx 1.5 / vy 0.3 / wz 2.0 = `link.CEIL`, the hard cap on every packet). The bridge
clamps again with its own `MAX_VX`. The `eye_*` mount knobs apply on the next frame
(a new `eye_floor_size` triggers a full re-fit from the four corner tags); a robot with its own value in
`config/robots/<id>.json` keeps that one.
Raised corner tags (on the fence): set `eye_field_tag_height` (m, floor to tag face; 0 = on the floor; this site
0.311 in params.json) live; the
calibration is lifted at once (no re-fit; `eye_cal.json` records `tag_heights_m`, FIELD CAM status shows
`camera_height_m` to check with a tape). Posts of different heights: add `eye_field_tag_height_<id>` per tag to
params.json (overrides, then live-editable); changing those re-fits from the corner tags (field empty), or press **Fit field**.
Lens angle: four small tags alone leave it (and the camera height) open. With the field measured between tag
centres in `config/field.json`, set `eye_fit_measured_field` and press **Fit field**: the tags are put on that
rectangle and the lens angle is then well determined (check `camera_height_m` against a tape). On at this site; the
eye takes the raw field.json rectangle, not the goal-edited play field. Fit limits `eye_cal_max_px` /
`eye_pose_max_px`: 3 px by default, 6 in params.json for the 0.5× lens.

Presets (`config/presets/<name>.json`, committed) hold only the keys they change. **Load** = base params
(params.json + defaults at app start) + the preset's keys; presets never stack, **Base** returns to base,
**Save current** writes only keys that differ from base. `_profile` names the robot profile `start` will use;
`_note` is shown. `_stack` (SPEC v1.1) = walker options Ready/start pass to fcctl, allowlisted: `speed_cap` 0.30–1.50
(`--speed-cap 0.80`), `heading_hold` on/off (`--heading-hold off`), `kick` on/off (`--kick on`: the leg-kick
controller, loaded inactive; with `free_kick` not off and no `kick` in the preset, Home adds `--kick on`; a Ready of a running stack keeps its stack). The header shows the active preset (`*` =
edited since) and its stack; each robot card shows the running `speed_cap`/`heading_hold` from `fcctl status`
(refreshed after a successful Ready) and warns when `max_vx` exceeds the robot's speed cap (unknown cap: stock
0.49) or the running options differ from the preset's. Each run's `params.json` records `preset`,
`preset_modified`, `preset_profile`, `preset_stack`, `profile_running` (acks), `stack_running`, `estops` and the
link address. Shipped (three):
- `play`: the demo brain at `max_vx` 0.8 (accel_vx 0.6, decel_vx 1.0, max_wz 2.0, `max_alat` 0.6, `wall_brake` 0.5;
  its `_note` has the why of every key), `free_kick` blue, the weaker keeper (`gk_commit` 0.7, `gk_lag_s` 0.6), under
  a walker cap of 1.5 (`_stack.speed_cap`). `stale_stop_s` 1.6 (the brain dead reckons through short tag dropouts).
- `gallop`: `play` with `gait_mode` gallop (sim only, never run on a robot).
- `slow`: walking speed (`max_vx` 0.15, same walker cap) for the first motion after a change.

Network: each robot has a list of control addresses, best first: `--udp-host` (what `fc/run.sh camera` resolves and
passes), robots.json `udp_host`, the mDNS name and Tailscale address from venues.json, the ssh alias. `link.py` sends
to the best one that answered lately and moves back when a better one answers; with no acks it tries them all
(`FC_LINK_PROBE=0` = the first address only). Tailscale is relayed: p95 up to 1.1 s on Nov 24 against ~8 ms on the
LAN. The card shows address, RTT, p95 and loss per robot.

Robot ops run `ssh <host> bash ~/fc-v1/robot/fcctl.sh ...` (host silent for 3 s: `pi@<mdns>` from venues.json, then
`pi@<udp_host>`) or `fc/robot/stage.sh <host>` in the
background; `start` and `ready` ask for confirmation because they home the legs or stand the robot up, and
the app then passes `--confirm` (`ready <profile> --confirm [--no-home] [stack options]`: stack off → homes and
stops, only for Home (`home=true`; every other Ready adds `--no-home`: stack off → refused, exit 7);
homed → stands, starts the bridge and re-arms an e-stop). `ready` and `down` stream their JSON progress lines
(`phase`, `elapsed`, `ok`, `msg`/`error`) into the op state and the Play card (timeout 300 s / 150 s); `phase`
from `ready`/`status` feeds the health light. `stop` and `down` are never refused, and never get `--force`. The host comes only from
`config/robots.json`; profile must be a `robot/profiles/*.sh` name (picked per robot in the UI; a preset's
`_profile` is the default), `imu_test` seconds an int in 1–900 with optional `mode` (bno|ros|auto) and
`condition` (a-z0-9_), and each remote argument is shell-quoted. `stop` is never refused by a running op;
`start` waits up to 180 s. POSTs need `Content-Type: application/json`
and, when the browser sends `Origin`, this server's own address (else 403).

Eye offline check (error vs. truth on rendered frames):
`python -m fc.eye --source synthetic --seconds 8 --save /tmp/eye.jpg`; calibration on a recording (tag moved / camera moved / pose re-solves, frame by frame):
`python -m fc.eye --source fc/runs/<run>/overhead.mp4 --fast --seconds 999`

Tests: `python -m pytest -q --fast fc/tests fc/robot/tests` before a push; without `--fast` and with
`overhead_perception/tests` before a robot restage (`final_project/conftest.py` lists what `--fast` skips).

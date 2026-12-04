# Floor session runbook (blue = `mts`, red = `pupper-red`; current Dec 1 night)

Run every step from the one screen at `/` (buttons; Space and Esc are the only keys you need); `/ops` and `python -m fc.ctl`
are for tests outside the show (`/ops` robot buttons skip the safety checks: never on demo day).
Each run saves `fc/runs/<UTC>-<test>/`. Stop at the first failed step and fix it. Sessions ≤ 10 min, let the Pi cool
between them. Presets: **`play`** (`max_vx` 0.8, owner Nov 30; the app starts with it; do not raise it) and **`slow`**
(0.15 m/s, first motion after a change). Both carry walker cap 1.5, so switching needs no down + Ready. What to test
and the pass criteria: [DEMO open threads](DEMO.md#open-threads-to-dec-3).

**Stops** (know them first). **Space** = zero speed at once, legs on (pauses a match, score kept; a pause nobody
resumes ends the match after 3 min). **Esc / E-STOP** = signed burst, legs off, damped drop, latched (card: BLUE
STOPPED) until **Get up** (card button; pauses a match). It also works during Home / Ready / a stuck stand (no
bridge yet): the app cancels the op and sends `fcctl.sh estop` over ssh (homing: stack stopped; else legs off; the
Ready never stands it afterwards; a press the bridge does not confirm within ~1 s also goes over ssh).
"NOT CONFIRMED" → press again; then lift and tilt it or its power switch (no
gamepad on the floor; ssh by hand: `bash ~/fc-v1/robot/fcctl.sh estop`). A playing robot's **fall** or
latch pauses the match and stops every robot at once; so does a playing robot without its link for 5 s (BLUE NO LINK; a shorter drop only holds that robot) or no
robot seen for 3 s (NO CAMERA). **Pause**, full time, a lost tag and a stale camera are
ordinary stops: the robots slow to zero over ~0.7 s. **Gamepad R3** = the E-STOP drop with no laptop or link (each robot
needs its own paired DualSense). The bridge also drops a robot tilted past 45°. Lie down STILL STANDING → R3 or support
it, never `down --force`. Pi side: [robot/README.md](robot/README.md).

**When the screen and the robot disagree.** READY but the robot is limp → **It fell**, then **Get up**. Ready / Get up
ends `exit 255` (the ssh dropped, the robot may have finished) → **Check**, then the card's button. Get up says
"couldn't re-arm … still E-STOPPED" → **Get up** again (the robot did not answer; it is still safely latched).
Screen greyed "App not reachable" → **STOP ALL / E-STOP ALL** stay clickable on top of it; if the app quit, the
robots zero their speed within 0.25 s by themselves; look at the Terminal that runs the app.

## Checklist (both robots)

| # | Action | Pass | If it fails |
|---|---|---|---|
| 1 | Charged batteries in, Pis power-cycled (clears a stuck I2C bus). Corner tags on their raised mounts (0.311 m), field empty, stands ready | `ssh mts hostname -I` / `ssh pupper-red hostname -I` answer | Wait 1 min; [network](#network) |
| 2 | **Stage both** only when robot files changed: `bash fc/robot/stage.sh mts` and `… pupper-red`, then `bash fc/robot/sha_check.sh <host>`. After a Visitor hook change also `ssh <host> bash ~/fc-v1/robot/dispatcher/install.sh`. (Dec 3 ~14:45: both MATCH, 50 files, at `ca99460`; hook installed on both Dec 1) | `MATCH`; install prints `"ok":true` | Read the diff; restage |
| 3 | Phone on its **USB cable**, straight into the Mac (the app selects the 0.5× ultra-wide lens itself and keeps Center Stage off; the log says `camera lens: lens ultra-wide`; for the 1× lens add `--lens main`, see [Camera lens](#camera-lens-05-or-1)). From **Terminal**: `fc/run.sh camera` (finds each robot's address by itself, at home or a venue). New site or camera moved: FIELD CAM **Fit field** (field empty, four corner tags; fits to the measured rectangle in `config/field.json`). **Edit goals** (L) only if a drawn goal mouth is off the real one: at a new site **Reset goals** first, then nudge ≤ 2 cm (a goal edit moves that end fence with it: 7 cm put the body 4 cm into the real fence). On eduroam: `fc/run.sh camera --venue eduroam` | No `WARNING: the phone camera is WIRELESS`; `[eye] camera 'phone' -> <the overhead phone> 1920x1080`; banner names both robots, `(lan)`; fit error < 3 px (limit 6), lens ~101° on 0.5× (~65-70° on 1×), camera ~2.48 m; field lines on the real fence; eye ≥ 15 fps | `macOS refused the camera`: start from Terminal / allow Camera for it. `CAL SUSPECT` / `not calibrated: <reason>`: fix what it names, Fit field. Camera dropped: it reconnects by itself; replug if it keeps saying not connected |
| 4 | **Battery** on each card (always shown with its age; click it to read now, idle only) | ≥ 25 % (below: the line is red and the Ready question says swap) | Swap; re-home on the stand |
| 5 | Each card at the bottom says what to do; press its big button. Unknown: **Check**. PUT … ON THE STAND, THEN HOME: both on stands, **Home all** (game column; one question). MOVE … TO THE FLOOR, THEN READY: both on the floor, **Ready all** | BLUE / RED IS READY (needs link acks); card: auth ok, loss ≤ 2 %, RTT p95 ≤ 120 ms | The card names the failed step. READY RAN, NO LINK: Wi-Fi / `udp_host`. Ready `imu` (exit 5) = at-rest tilt > 6°, robot left standing: lie it down keeping the stack (`python -m fc.ctl down <robot> --keep-stack`; the card offers only Stack off), level on the stand, `ssh <host> bash ~/fc-v1/robot/fcctl.sh imu-level check` (needs the stack running; expect < 2°; else `imu-level` re-levels), then Ready |
| 6 | Place the ball and the robots. **Who plays**: Both (or one robot for the fallback game), match length; **Start** (countdown, then play from where everything is; enter the demo window with both robots READY: a cold Home + Ready is ~1 min per robot). **Pause / Resume**, **Restart** (asks, 0-0), **End** (asks). Start needs every playing robot READY | Every phase runs; calibration holds | After a goal it waits for the ball at rest (PLACE THE BALL): **Go now** if the camera misses it; note it |
| 7 | **After a fall** the match pauses (BLUE DOWN, every robot stops) and its card shows the steps: stand it on its belly or feet, **Get up** (refused on its side), then **Resume**; or **Resume without BLUE**. The app missed a fall: **It fell** on its card (pauses, legs off), then the same steps. NO LINK / NO CAMERA pause: fix it (the card says which), then Resume | Robot READY again, match resumes | R3; Stack off, Home on the stand |
| 8 | Between slots: **Lie down** on the card (asks first; stays homed; Ready stands it again). End: **Stack off** (card OFF: Home on the stand next time) | Lies down | STILL STANDING: R3 |

**Red, still to do** (once; R3 first, before two-robot play: [DEMO](DEMO.md#open-threads-to-dec-3) tests 0 and 11): pair its own DualSense on red (`bash ~/pupperv3-monorepo/robot/utils/pair_ps5_controller.sh`,
hold PS+Create; R3 must drop red, not blue); `ctl robotcal red` on the live camera; step fwd 0.8 facing east and west
(`ctl test step robot=red vx=0.8 --wait`): same-sign `heading_bias_deg` both ways → add the mean to
`eye_yaw_offset_deg` in `fc/config/robots/red.json`, repeat until < 5°.

## Untested on the floor (built Dec 2 night): check on first use

Everything here passed tests or the sim only. **The owner only operates and says what they saw; agents do the rest**:
after each floor run (or when the owner reports a problem) an agent reads the newest run folder, matches it against these
rows, tells the owner in one line per row what passed and what to do next, deletes the rows that passed on the floor,
updates STATUS, and finds and fixes the cause of a failure (or rolls back, below) before the next run. The owner never
greps logs, edits files or types git. **Where to look when something fails** (agents): the card's last-error line; the
Terminal running `fc/run.sh`; the run folder `fc/runs/<UTC>-<test>/` (`events.jsonl`: `ev` lines are what the app said,
`m` the match phase / score / clock, `c.<robot>` the command sent `[vx, vy, wz, tag]`, `d.<robot>` the brain's role and
phase; `overhead.mp4` the video); on the robot `~/fc-v1/logs/` (`ready.log`, `bridge.log`, `estop-*.json`) and
`python -m fc.ctl status`. **Rollback**: the screen before these changes is commit `2dff678`
(`git checkout 2dff678 -- final_project/fc/ui final_project/fc/app.py`, restart the app); the brain before the fence
fixes is `brain.py` at `8e47eaf` (presets and app limits changed with it). An agent rolls back only when the owner says
so, then restarts nothing: it tells the owner to restart the app.

**Dec 3 fixes (U14-U20), one at a time.** Each is its own commit with its own switch, so a failure is pinned to one
change: the lens `--lens keep` (`FC_CAM_LENS=0`), the pick widening `FC_BALL_WIDEN=0`, the link search `FC_LINK_PROBE=0` (each in front
of `fc/run.sh camera`, then restart the app); the brain rule and the rest by `git revert <commit>`. Robot side (U18,
U19) needs both robots restaged (step 2, owner's OK) and `sha_check` MATCH first. Order on the floor: U14 at start-up,
U16 / U17 at the ball pick, U19 / U20 / U18 at Ready, U15 in the first match.

| # | Change | Check (when) | Pass | If it fails, look at |
|---|---|---|---|---|
| U1 | **Start-up finds the robots by itself** (`fc/run.sh camera`, no `--venue`; never type `--udp-host`) | Step 3 | Banner names both robots with an address; each card's link comes on after Ready | Terminal: `robot address lookup failed` or `unreachable over ssh ... no --udp-host` is fine now: the link tries every address (U20). ssh "host key changed" = a different robot at that address (never accept blindly) |
| U2 | **The one screen** (`/`): game column, robot strip, Camera card, no menus | Steps 3-8 | Every step from a visible button; nothing clipped on the projector | Screen blank / stale: the page's "App not reachable" banner = the app died (Terminal). A button greyed: hover it, its reason is the server's. Rollback above |
| U3 | **Battery** always on the card (% and age) | Step 4 | Real % within a minute of start; click reads now | "not read yet" for > 2 min: `python -m fc.ctl op robot.battery robot=blue`; the app reads it every 90 s only while idle |
| U4 | **Ready retries the stand** (3 tries, ~10 s each lookup) | Step 5 | READY; or "nothing moved, press Ready again" | `ready.log` on the robot (ROS discovery); card error names the step |
| U5 | **E-STOP before the bridge runs** (over ssh, seconds) | DEMO test 14, robot on the stand | Ready cancelled, never stands; card says legs off / stack stopped | `ev` lines `E-STOP <robot>: ... sending fcctl estop over ssh` then `sent over ssh` or `NOT CONFIRMED` → press again, then lift and tilt it; robot `estop-*.json` |
| U6 | **Match controls**: Start, Pause / Resume, Restart (asks), End (asks); K / Start / tests / presets refused mid-match; Reset refused while paused | Step 6 | Each does what it says; score never wiped without the question | `m` lines (phase); `ev` lines name every action and refusal |
| U7 | **Link loss pauses the match** (`<ROBOT> NO LINK`) | Only if it happens | Match paused, score kept; Resume (or Resume without it) after the link is back | `ev` `NO LINK to <robot>`; card link / RTT; Wi-Fi (`fc/run.sh net status`, AWDL guard: notes/mac-setup.md) |
| U8 | **Camera loss pauses the match** (`NO CAMERA: no robot seen`, after 3 s with no playing robot seen) | Only if it happens; one-robot game: your body hiding its tag 3 s does it too | Paused; Resume once the Camera card shows fps again | Camera card fps; Terminal for `picture frozen` / `no frame` (the phone gets 15 s to reopen) |
| U9 | **It fell** (a fall the app missed): pauses, legs off, card shows the Get-up steps | DEMO test 17, on a robot standing still | Card red with 3 steps; Get up; Resume | `ev` `E-STOP <robot> (operator: fell ...)`; Get up refused on its side: set it on its belly |
| U10 | **A goal during a pause counts**; Resume then waits for the ball at rest | Only if it happens | Score +1; PLACE THE BALL; **Go now** if the camera misses the still ball | `ev` `GOAL`; `m` phase `restart` |
| U11 | **Fence play** (body footprint, dribble ramp, own-end push, corner latch) | DEMO test 15 | No attacker parked > 3 s at a fence ball; ball moves along the fence; corners left to the referee | `c.<robot>` vx near 0 while `d.<robot>.role` is attack and the ball is by a fence = pinned again: keep the run folder and its time; `corner_hold` flapping = corner latch |
| U12 | **Body size guess** (`body_half_w` 0.12, `body_half_l` 0.17 m) | DEMO test 16 (ruler) | Measured values in `brain.py` TUNE | Too small: bodies scrape the fence; too big: the robot won't reach a fence ball |
| U13 | **Turning at a fence is not guarded** (known gap, not a change) | Watch in test 15 | No body corner hits the fence while it turns | Note the time; it is a later fix |
| U14 | **The app picks the phone's 0.5× lens** (085bd07, from Tej; needs `pyobjc-framework-AVFoundation`, installed Dec 3) | Step 3 | Terminal: `camera lens: lens ultra-wide, zoom 1.0, center_stage False`; Fit field lens ~101° | `lens unchanged (...)` names why. Off: start with `FC_CAM_LENS=0`. `run.sh` installs missing packages; offline it warns and starts (be07acc) |
| U15 | **Blind-at-goal hold ignores a late whole frame** (912ee42; from Tej's replay: holds 24 % → 0.9 % of near-goal ticks on his laptop, ours 3.0 % → 2.3 %) | Every match | Robots near a goal keep playing; they stop there only while their tag or the ball is really hidden | `d.<robot>.blind == "goal"` while every fix in the frame is equally old = the rule; a robot driving on with its tag hidden under the goal frame = too loose. Rollback: `git revert 912ee42` |
| U16 | **Pick colour covers the shaded rim** (62c3ae7) | Camera card **Pick colour**: click the centre of the still ball, before the first match | `ev` `ball colour calibrated ... 1 candidate(s)` and the ball tracked where it is (the `covers N %` is measured around the click: an off-centre click reads low; Fit field first, else it measures a 12 px guess) | Candidates > 1 or the ball seen where it isn't: start with `FC_BALL_WIDEN=0` and pick again (the old narrow pick); keep the run folder |
| U17 | **Pick refuses the other ball's colour; the profile sets the ball radius at start** (9d4dea9) | Only if it happens: picking the orange ball while Purple is active | Refused: `that colour is the orange ball's ... switch Ball to Orange first`; nothing saved | A start `ev` `ball: field.json ball_radius ... differs` = someone hand-edited field.json; set the size on the camera card |
| U18 | **A dead bridge receiver exits the bridge** (6ac5b2a; needs both robots restaged) | Only if it happens: READY RAN, NO LINK | Card: `Bridge stopped: [bridge] FATAL ...` instead of a live-looking bridge with no acks; Ready starts a new one | Robot `bridge.log`: the traceback under the FATAL line is the bug; keep it |
| U19 | **Wi-Fi power save off** (7f297c6; needs restaging; Tej turned it off by hand on both Dec 2) | Step 5, each Ready | No `Wi-Fi power save ON` line on either card; `ready.log` says nothing about it, or `was ON ... turned off` | `could not be turned off (sudo -n?)`: passwordless sudo is gone on that Pi. Permanent: `provision.sh --apply-os` (owner types the hostname) |
| U20 | **The link finds a working address by itself** (469a5c3) | Step 5 (Ready) and every match | Link on within ~3 s of Ready, `Link <ms>` with no `via Tailscale` (on Tailscale it keeps trying the better addresses and moves back when one answers) | `Link OFF: trying every address` for > 10 s after READY: the bridge is not answering on any address (`bridge.log`, U18), not an address problem. `/state` `link.<robot>.candidates` lists each address, its error and ack age. Off: start with `FC_LINK_PROBE=0` |
| U21 | **eduroam login** (net.sh add --eap; not tried on a robot yet) | Before Ready, laptop on eduroam | `net add eduroam ...` prints `server check: domain stanford.edu, system CAs` on both; `net join eduroam --robots blue` joins (then red, then `net prefer eduroam`); `net status eduroam` shows `online` and `-> control 100.x (tailscale)`; then U20 and a few minutes of driving: no NO LINK pause, `Link` p95 ≤ 120 ms | `certificate refused (...)`: the server's name or CA differs: re-add with `--domain` from the printed name, or `--ca-cert <pem>` exported from the Mac's eduroam profile. `refused the user name or password`: user format (`sunetid@stanford.edu`) or try `--eap-method ttls --phase2 pap`. Off: `net up visitor` / `tplink` |
| U27 | **Bridge never freezes on its state file** (the once-a-second save runs on its own thread; needs restaging). Dec 2: blue stood ~5 s mid-dribble twice, `MUX LOST … mux_stalled` | Every match after the restage | No robot stops for seconds while its card still shows the link; `ssh <host> grep -c "MUX LOST" ~/fc-v1/logs/bridge.log` does not grow | It still happens: the save was not the blocker; note the time, send the run folder and `bridge.log`. Ready fails "link didn't start" right after the restage: `bridge.log` traceback, restage the previous commit |
| U28 | **Get up / Ready never ends READY on a limp robot** (no answer from the controllers = still E-STOPPED; needs restaging) | DEMO test 14, each Get up | Get up either stands it or says "couldn't re-arm … still E-STOPPED, press Get up / Ready again" and the card still offers Get up. The same after any other failed Get up / Ready before the legs-off is confirmed (a stack option mismatch, a start that never got READY): still E-STOPPED | READY and limp: **It fell**, Get up; note it |
| U29 | **E-STOP: unconfirmed presses go over ssh after ~1 s; an old press never drops a later Get up** | DEMO test 14; and once: E-STOP, Get up, watch it stay up | The stop is confirmed within seconds; after Get up the robot stays standing. Get up / Ready pressed while a stop is still travelling over ssh is refused ("E-STOP … still on its way": wait for its result, press again) | Robot drops at the end of a Get up: `_estop_pending` in `app.py`; send the run folder |
| U30 | **Operator screen, Dec 3 audit fixes**: STOP ALL clickable over the greyed screen; Pause / Resume / Go now cannot take each other's click (a click within 0.5 s of the button changing is ignored); a failed Home / Ready keeps its message; Lie down asks; **It fell** sends the stop at once (the match pauses by itself); a link lost during a pause no longer re-pauses the first Resume | Steps 5-8 | Each as described | A second click needed right after a button changed: that is the 0.5 s guard. Anything else: note the button and the time |
| U31 | **No celebration** (`celebrate_style` none: after a goal both stop, PLACE THE BALL) | First goal | No spin, no walk by the fence; the usual restart | Back: test bench, `celebrate_style` |
| U32 | **Ball on the attacked end fence beside the post is slid toward the mouth** (`end_along` 1: parallel to the fence, or 10-20° into it when the ball touches it; before: aimed straight at the goal, 30-70° into the fence) | Place the ball on the end fence 20-40 cm outside a post, striker 1 m out, no keeper; then with the keeper | The striker comes in beside the fence on the outer side and pushes the ball along it to the mouth; it goes in or the keeper takes it. Tags stay seen next to the goal frame (no NO CAMERA, no frozen robot on the picture) | Pinned > 3 s, or the tag is lost by the goal: test bench, `end_along` 0 (old aim); note where the ball and robot were |
| U33 | **Ball by a post just in front of the line is pushed in** (`aim_cone_deg` 45: close to the mouth the aim is at most 45° off straight-in; before: at the far side, along the goal line into the keeper) | Ball touching the inside of a post, 5-15 cm in front of the line, striker 1 m out, keeper at its guard spot | The striker lines up on the field side and pushes it over the line | It stalls > 5 s or shots near the goal get worse: test bench, `aim_cone_deg` 0; the referee frees the ball |
| U34 | **Dribble: no weak turn bursts** (one turn threshold in line mode) | Any carry | Straight carries without a small left-right twitch every few seconds | `c.<robot>` wz flipping 0 ↔ 0.15 during `dribble`: `_head_db` in `brain.py` |
| U22 | **Defender stands still** (two-threshold hold, jockey / keeper heading band; Dec 3) | First match, watch the robot without the ball | It stands quiet between moves: no shuffle in place, no turn twitch; it still follows the ball sideways and faces it within ~10° | `c.<robot>` flipping 0 ↔ ~0.02 in `jockey` / `guard` = the hold again; defender late to the ball = the band too wide (`hold_db_m`, the 5.0 in `_defend`). Revert: this commit's `brain.py` |
| U23 | **A link blip does not pause the match** (pause after 5 s without the link) | Only if it happens; on eduroam expect it | `ev` `NO LINK to <robot>` then `link to <robot> back`, the match never paused; the robot stood < 5 s and walked on | Paused although the gap was short: `LINK_PAUSE_S` in `app.py`. A robot walking with no acks > 0.5 s would be a bridge ttl fault: E-STOP |
| U24 | **Ready stays READY when one status ssh is lost** | Step 5 on eduroam | After READY the card stays READY and Start is offered | Card back to NOT CHECKED with `Link <ms>` shown: `_refresh_status` in `app.py` |
| U25 | **Buttons hold still** (no status on hover; E-stop at the row's right end; double click = one press) | Steps 5-6 | Pointing at Home / Ready changes nothing; the click shows Checking…, then the question; a double click on Pause pauses once | Ready takes ~5 s longer to ask over Tailscale (the status now starts at the click) |
| U26 | **Get up after your own E-STOP** (the card's big button, Dec 3; before: Stack off) | DEMO test 14, after the E-STOP check, robot set on its belly or feet | Card BLUE STOPPED with the 3 steps; **Get up** stands it and it is READY in ~45 s, no homing | Get up refused or it does not stand: **Stack off** beside it, on the stand, then Home (the old path). Revert: `robot_state` in `play.py` |
| U35 | **Free kick** (on in the `play` / `gallop` presets; [below](#free-kick-optional)) | DEMO test 19 | Kick card phases switching → blending → playing → returning → done in ~9–10 s; ball moves; walker back; result banner right | The banner `why` and the run folder `ev` lines `Free kick: …`; robot `~/fc-v1/logs/bridge.log` lines `KICK`. "no kick controller": the stack was homed before the free kick was set (Stack off, Home on the stand). "arming refused: motion in the last 0.3 s" / "turning" on the PLACE THE BALL screen: the robot was still settling; it arms again by itself (3 tries, then KICK does the whole kick, ~7 s). "failed: clip never started": the stock controller took no clip request: keep the bridge log, free kick off |

## Free kick (optional)

On in the `play` / `gallop` presets (`free_kick` blue; base default off). Before the first kickoff of Pupper vs Pupper, one robot keeps goal and the other
kicks a placed ball with the leg-kick policy (the course student slot, as in the Nov 16 kicks). Goal: the kicker gets
the first ball. No goal: the goalie gets it. The free-kick goal does not count. No homing after the kick: the kicker
switches back to its walker (~4 s) and the match goes on.

1. Robot files changed: stage both robots and do a check (checklist step 2).
2. Set **Free kick** on the game column (Blue kicks / Red kicks / Coin toss; Right paw) **before Home all**: Home loads
   the kick policy into the student slot. A robot homed before that: Stack off, then Home on the stand. Ready all.
3. **Start**. The goalie walks onto its goal line, 0.25 m to the side away from the aim (`free_kick_keeper_y_m`), and
   holds there; the kicker walks to its spot 0.9 m out, facing 0.15 m off the goal centre on its paw's side
   (`free_kick_aim_m`, `free_kick_aim_side` foot: right paw, right of centre).
4. **PLACE THE BALL** at the kicker's paw (the ring). Right paw: ball centre 26 cm ahead of the body centre, 4.6 cm right
   of the midline (it almost touches the chest). Meanwhile the kicker, 1 s after it stops, switches into the kick pose
   (~4 s; the screen says "in the kick pose: press KICK"). No time limit: nothing starts by itself.
5. Hands clear, then press **KICK** (a button only, no key): the kick plays at once (paw contact 1.45-2.45 s later; no
   countdown). **P pauses here too**: the kicker leaves the kick pose, Resume starts the free kick again. Once the ball moves, the
   goalie goes for it, slow and late (`free_kick_keeper_*`). The banner says GOAL / SAVED / NO GOAL and who gets the
   first ball, and stays.
6. Press **END FREE KICK** (any time, any stage): both walk to their kickoff spots. Put the ball on the ring 40 cm
   toward the winner (`free_kick_ball_m`); the countdown starts when it is still there (**GO NOW** if not). Play.

Stops: Space aborts the kick (switch back to the walker). Esc / E-STOP and R3 drop the robot as always. Do not press
square on the kicker's gamepad (it selects the kick slot). A refused or failed kick gives a normal kickoff.
Tuning on the floor (`python -m fc.ctl set KEY=VALUE`): `free_kick_aim_side` left|right, `free_kick_aim_m`,
`free_kick_keeper_vmax`, `free_kick_keeper_lag_s`.

## Camera lens (0.5× or 1×)

The phone's own screen does not decide the lens: macOS picks it per app, and the app sets it at every camera open.

| Lens | Start with | Log line | Healthy Fit field lens |
| --- | --- | --- | --- |
| 0.5× ultra-wide (default) | `fc/run.sh camera` | `camera lens: lens ultra-wide, zoom 1.0` | ~101-103° |
| 1× main | `fc/run.sh camera --lens main` | `camera lens: lens main (1x), zoom 1.0` | ~65-70° |
| whatever macOS has | `fc/run.sh camera --lens keep` | none | either |

- **Switching lens**: restart the app with the other `--lens`, field empty, four corner tags in view. A saved fit made on
  the other lens is dropped by itself (`cal none: the saved fit was made on the ... lens`) and the app fits again; no
  Fit field press needed. With `--lens keep` it cannot tell: the card shows CAL SUSPECT, press **Fit field**.
- **Nothing else depends on the lens**: Fit field sweeps 30-120°; tracking, ball and brain use only the fitted result.
- **1× needs** all four corner tags, both goal backs and a robot's raised tag at the far fence inside the picture
  (narrower view: camera higher or further back). Tags near the picture edge drop out first.
- **Trouble**: lens number far from the table = wrong field size typed (use the size Fit field recommends) or the other
  lens than you think (read the log line). `lens ... (asked for main: not switched)` = the phone refused: unplug and
  replug it, restart. Code: `set_ultra_wide`, `lens_mismatch`, `Eye._lens_check` in [eye.py](eye.py).
- **Untested on the floor** (built Dec 3): the 1× path end to end. First use: start with `--lens main`, check the log
  line, the lens number and that poses appear without pressing Fit field.

## Gait mode (optional)

`gait_mode` picks the gait per match (brain.py doc): **auto** = today (default), **trot** = never the fast gait
(`python -m fc.ctl set gait_mode=trot`), **gallop** = the fast gait on open runs only (preset **`gallop`** = play +
gallop; or `set gait_mode=gallop`). Back: `set gait_mode=auto` or load `play`. First gallop run: blue alone, 3 min,
Space ready. Watch each up-shift and down-shift (a lurch?), the stop before the ball after a fast run (overrun?), any
turn at speed. The run log's brain debug says why it trots (`gate`: ball, heading, short, fence, robot, slow, ...). Record `tilt20_frac`, `tilt_max_deg`
and the run folder. A tilt over 20° or a ball overrun: back to auto and note when it happened.

## Network

Two links: **ssh** (Home/Ready/Battery) goes to the robots.json host (Tailscale alias); silent for 3 s → `pi@<mdns>`,
then the venue address. **Control** (UDP 9870) goes over the room's Wi-Fi (`fc/run.sh camera` asks each robot its address;
Tailscale is relayed and slower). `fc/run.sh net …` does both robots over ssh ([fcnet](tools/fcnet.py) →
[robot/net.sh](robot/net.sh)); venues and their order: [config/venues.json](config/venues.json). Change networks
before **Ready** (a switching robot loses its link; the bridge holds zero).

**CODA (owner Dec 3): the owner's TP-Link router, SSID `TP-Link_03CC` (venue `coda`); eduroam is the backup.** The
robots do not know `TP-Link_03CC` yet (they know its 5 GHz name `TP-Link_03CC_5G` from home, and Stanford Visitor).
1. Power the robots. Each joins a network it knows (Stanford Visitor signs in by itself). `fc/run.sh net status coda`
   shows where each one is; the laptop reaches them over Tailscale.
2. **Owner, once** (the only typed step: the password is typed hidden, goes over ssh stdin into a root-only file on
   each robot, and is never stored in the repo or a log): `fc/run.sh net add "TP-Link_03CC"`. Both robots print
   `saved … (in range now)`. `not in range here` = the router is off, too far, or the name is spelled differently.
3. Agent, one robot first: `fc/run.sh net join "TP-Link_03CC" --robots blue`, then `fc/run.sh net status coda --robots
   blue` must show `TP-Link_03CC` and an address. A wrong password fails here and the robot goes back to the network
   it was on (repeat step 2). The same for red. Only then `fc/run.sh net prefer coda` (`TP-Link_03CC` 100,
   `TP-Link_03CC_5G` 90, Stanford Visitor 80: after a reboot the robots come back to the router by themselves).
4. Laptop on `TP-Link_03CC` too (never "Stanford": it blocks UDP to Visitor robots), then `fc/run.sh camera`: the
   banner must say `(lan)` for both robots. `(tailscale)` = laptop and robot on different networks: fix before a match.
5. Router without internet: Tailscale is down, so ssh falls back to `pi@<name>.local` by itself (each command ~3 s
   slower) and the laptop has no internet either (no agent help from this Mac). Give the router an uplink if the room
   has an Ethernet port.

Wrong network later: `fc/run.sh net up coda` (~10–30 s). Change networks before **Ready**.

**Fallbacks, in order** (laptop joins the same network, then `fc/run.sh camera`):
1. `net up visitor` (laptop on **Stanford Visitor**; the hook on each robot presses the sign-in ACCEPT; by hand:
   `fc/run.sh net join "Stanford Visitor"`).
2. The router's 5 GHz name, which the robots already know: `net up tplink` (same list as `coda`).
3. Robots online but no shared network: `camera --venue tailscale` (slower; fine for slow play).
   **eduroam** (personal routers fail in the room): once, `fc/run.sh net add eduroam --eap <sunetid>@stanford.edu
   --domain stanford.edu` (the owner types the password, hidden; it goes over ssh stdin into a root-only file on each
   robot; the robot only logs in to a server whose certificate is for `*stanford.edu`). Then one robot first:
   `net join eduroam --robots blue` (connects, changes no priority: a failed login falls back to the old network by
   itself), `net status eduroam --robots blue` must show `online` and `-> control 100.x (tailscale)` (join says ok
   even behind a sign-in page); the same for red; only then `net prefer eduroam` (eduroam first on both), and
   `camera --venue eduroam` (control over Tailscale: eduroam devices usually cannot reach each other). Not
   `net up eduroam` for the first join: it raises the priority before the login is proven. A failed join
   says why: the server's certificate name, or "refused the user name or password". After the demo:
   `fc/run.sh net forget eduroam`, then change the SUNet password.
4. A robot unreachable: Ethernet to the laptop + macOS Internet Sharing, `ssh pi@pupper-red.local` (blue
   `pi@mts.local`), `bash ~/fc-v1/robot/net.sh up "Stanford Visitor"` (or `status`, `radio-on`).

**Record each session:** run folder names, pass/fail, and what the summary misses (sounds, stumbles, fence touches).
Then update [STATUS.md](STATUS.md) and close items in [DEMO.md](DEMO.md#open-threads-to-dec-3).

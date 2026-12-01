# Floor session runbook (blue = `mts`, red = `pupper-red`; current checklist, Nov 30)

Run steps from the UI (home `/`, Play `/play`, tests `/ops`) or `python -m fc.ctl`; each run saves
`fc/runs/<UTC>-<test>/`. Stop at the first failed step and fix it. Sessions ≤ 10 min, let the Pi cool between them.
Two presets: **`slow`** (0.15 m/s) and **`play`** (max_vx 0.75; the app starts with it). Both carry `_stack` speed_cap 1.5,
so slow ↔ play needs no down + Ready. **Play speed: `ctl set max_vx=1.0 wall_brake=0.5`** (1.2 was clean, 1.4 fell
Nov 27: [STATUS](STATUS.md)); back with `ctl preset play`.

**Stops** (know them first). **Space** = zero speed, legs on (UI tab focused; pauses a match, score kept; a pause nobody resumes ends the match after `pause_end_s`, 3 min). **Esc /
E-STOP** = signed burst, legs off, damped drop, latched until **Get up** (card button or **G** on Play; "NOT CONFIRMED" → R3). **Gamepad R3** = the
same drop, works with no laptop or link (each robot needs its own paired DualSense). The bridge also drops a robot tilted
past 45°. `down` lowers it gently; STILL STANDING → R3 or support it, never `down --force`. Pi side: [robot/README.md](robot/README.md).

## Network on demo day

Two links: **ssh** (Ready/down/status) goes to the `robots.json` host = Tailscale alias, so it works from any network
with internet (if it does not answer in 3 s the app uses `pi@<mdns>` from venues.json, then the venue address); **control** (UDP 9870) should go straight over the room's Wi-Fi (Tailscale is relayed: p95 90–140 ms,
spikes). One command set does both robots over ssh: `fc/run.sh net …` ([fcnet](tools/fcnet.py) → [robot/net.sh](robot/net.sh)).
Venues and their network order: [config/venues.json](config/venues.json) (`coda`: CODA router > Stanford Visitor > TP-Link).
Do network changes before **Ready** (a robot switching networks loses its link; the bridge holds zero).

**Before (once both robots are on and staged with the latest `robot/`):**
1. Put the CODA router's SSID in `config/venues.json` (replace `CODA-TBD`).
2. `fc/run.sh net add "<CODA SSID>"` (password typed once, hidden; goes to each robot over ssh stdin into a root-only
   NetworkManager file, never in a command line, log or the repo). Works while CODA is out of range.
3. `fc/run.sh net prefer coda` → both robots print `CODA 100, Stanford Visitor 90, TP-Link 80`; missing = add it.
   NetworkManager uses priorities when it picks a network; it does not leave a working one (that is `net up`).
4. Test the path at home: `fc/run.sh net up tplink`, `fc/run.sh camera --venue tplink`, card RTT p95 ≤ 120 ms.

**At the venue (2 min):** laptop on the venue Wi-Fi (CODA; never "Stanford" for Visitor robots: it blocks UDP to them).
1. `fc/run.sh net status coda`: each robot shows its SSID, address, online, Tailscale, `-> control <addr> (lan)`.
2. Not on the right network: `fc/run.sh net up coda` (switches to the first venue network in range, ~10–30 s, then reports).
3. `fc/run.sh camera --venue coda`: asks each robot its address at start; banner lines `fcnet: -> blue control …`.
   `(tailscale)` there = laptop and robot on different networks: fix that before a match. `--udp-host` by hand still wins.

**Fallbacks, in order** (laptop joins the same network each time, then `--venue` with that name):
1. CODA router misbehaves → `fc/run.sh net up visitor` (laptop on **Stanford Visitor**). The sign-in ACCEPT is pressed by
   the NetworkManager hook on each robot (installed on both Nov 30 16:19, operator-approved; fired on red: logged
   "already online" after a reconnect); `fc/run.sh net join "Stanford Visitor"` presses it by hand. Visitor clients
   reach each other (~8 ms).
2. Visitor fails → plug in the TP-Link router, `fc/run.sh net up tplink`.
3. Nothing shared works but the robots have internet → `fc/run.sh camera --venue tailscale` (relayed, slower; fine for slow play).
4. A robot on no network and not reachable over ssh: Ethernet cable to the laptop + macOS **Internet Sharing** (Wi-Fi →
   USB LAN), replug, `ssh red-eth` (= `pi@pupper-red.local`; blue `pi@mts.local`), then
   `bash ~/fc-v1/robot/net.sh up "Stanford Visitor"` (or `status`, `radio-on`). Both radios are on (Nov 30); `net.sh`
   turns a radio back on if needed.
After a network switch the app's ssh may hold a stale connection; `net up/join` close it (`ssh -O exit <host>`).

## Checklist (blue first; red follows the robot 2 block)

| # | Action | Pass | If it fails |
|---|---|---|---|
| 1 | Swap the battery, power-cycle the Pi (clears a stuck I2C bus). Tags on, corner tags down, mat and stand ready | `ssh mts hostname -I` answers | No answer: check the power, wait 1 min, Wi-Fi section above |
| 2 | `bash fc/robot/sha_check.sh mts` (restage with `bash fc/robot/stage.sh mts` if robot files changed) | `MATCH` | Read the diff; restage |
| 3 | Phone on its **USB-C cable** (wireless = Wi-Fi lag, [README](README.md)). Start the app: `fc/run.sh camera` (robots with a host in `robots.json`, preset play; the banner names both). No `WARNING: the phone camera is WIRELESS`. New site or the camera moved: field empty, four corner tags in view, Home → FIELD CAM **Fit field** (idle only) | Card: auth ok, loss ≤ 2 % (`fcctl check` limit 0.02), RTT p95 ≤ 120 ms (over 250 = not ready); calib < 3 px, eye ≥ 15 fps; eye message `calibrated: tags … verify` | `not calibrated: <reason>` / `CAL SUSPECT`: fix what it names (hidden or moved corner tag), then Fit field. Camera feed dropped: the eye reconnects by itself (`camera reconnecting (N s): <why>`, then `camera back`); if it keeps saying `… not connected`, wake/replug the phone; restart the app only if that fails |
| 4 | Both robots on their stands: **Home all** (one question, Enter). Cards say MOVE … TO THE FLOOR: both on the floor, **Ready all**. **Battery** on each card | Cards: BLUE / RED IS READY; `status`: `speed_cap` 1.5. A failed step names itself on the card (e.g. `Ready: link didn't start: …`); Ready fails `imu` (exit 5) = at-rest tilt > 6° | Robot is left standing: **Lie down + stack off**, then `fcctl.sh imu-level check` on the stand |
| 5 | **Solo dribble** (Push ball) at `max_vx` 1.0: 3 open, 3 wall, 2 corner balls (needs a straight fence) | Goals; no fence contact or tip; trapped corner = referee touch | Note the run; larger `wall_margin_m` |
| 6 | Play modes strip: **Goalie** 2:00 vs Shrish (new pre-shot hedge 10e77b6), then **Offense** 3:00 (put the ball back after each goal) | Goalie end card: saves vs Nov 27's 14/18; robot visible > 95 %. Offense: goals counted, robot waits for the ball, never carries it back | Note shots and positions |
| 7 | **Show flow**: **W**, **W**, then **Pupper vs Pupper** (or Human vs Pupper) 1:30 from the modes strip | Every phase runs, inside the fence margin; calibration holds (no restart) | **P** to start; note the stuck phase |
| 8 | Between slots: **Lie down (stay homed)** (next: Ready on the floor). End: **Lie down + stack off** | Lies down; stack kept / stopped | STILL STANDING: R3 |
| B | *Optional* backward ladder ([walker-backward.md](notes/walker-backward.md#ladder-operator)): one robot, `ctl preset play` (slow's max_vx 0.15 would clip the step), spotter, ≥ 1.5 m clear behind. Baseline on today's stack: `ctl test step robot=blue vx=-0.3 seconds=1.5 --wait` ×3. Then per cap X = 0.4, 0.45: `ctl down blue`; stand: `ctl ready blue --home --back-cap X`, `ctl ready blue`, `ctl drive blue -X 0 0 1`, `ctl down blue --keep-stack`; floor: `ctl ready blue`, step `vx=-X` ×3 | `status` `back_cap` = X; no fault on the stand; 0 falls, `gain_lin` within ±10 % | **Stop the ladder** at any stumble, tilt > 15°, heading change > 20° in a step; R3. Back to today: down, then Ready without `--back-cap` |

## Robot 2 (`red`) first motion — Shrish present

Prereqs from [PROVISION.md](robot/provision/PROVISION.md): `ssh pupper-red` works, `provision.sh --check pupper-red red red 11` READY.

| # | Action | Pass |
|---|---|---|
| R1 | Pair red's own DualSense: `bash ~/pupperv3-monorepo/robot/utils/pair_ps5_controller.sh` on red (hold PS+Create) | `--check` 21/21; R3 drops red, not blue |
| R2 | Robot level on the stand, legs off: `ssh pupper-red bash ~/fc-v1/robot/fcctl.sh imu-level`, then `imu-level check` | Level < 2° homed on the stand |
| R3 | Tag-11 board in a colour other than blue's, then `ctl robotcal red` on the live camera | Red tracked with the tag covered |
| R4 | Preset slow, red only (`--robots red`): Ready on the stand, then floor; stops (Space, Esc, R3) | Each stop works |
| R5 | Step fwd at 1.0 facing east and west | Gain, `heading_bias_deg` per direction. Same sign both ways: add the mean to `eye_yaw_offset_deg` in `fc/config/robots/red.json` (top level; the eye picks it up within ~1 s), repeat until < 5° |
| R6 | Both robots, `max_vx` ≤ 1.0: show flow 1v1 | Anti-ram holds, bumps at walking pace only |

**Record each step:** run folder names, pass/fail, and what the summary misses (sounds, stumbles, fence touches).
After the session, update [STATUS.md](STATUS.md).

# Floor session runbook (blue = `mts`, red = `pupper-red`; current Dec 1 night)

Run every step from the UI (home `/`, Play `/play`); `/ops` and `python -m fc.ctl` are for tests outside the show.
Each run saves `fc/runs/<UTC>-<test>/`. Stop at the first failed step and fix it. Sessions ≤ 10 min, let the Pi cool
between them. Presets: **`play`** (`max_vx` 0.8, owner Nov 30; the app starts with it; do not raise it) and **`slow`**
(0.15 m/s, first motion after a change). Both carry walker cap 1.5, so switching needs no down + Ready. What to test
and the pass criteria: [DEMO open threads](DEMO.md#open-threads-to-dec-3).

**Stops** (know them first). **Space** = zero speed at once, legs on (pauses a match, score kept; a pause nobody
resumes ends the match after 3 min). **Esc / E-STOP** = signed burst, legs off, damped drop, latched (card: BLUE
STOPPED) until **Get up** (card button or **G**; pauses a match). It also works during Home / Ready / a stuck stand (no
bridge yet): the app cancels the op and sends `fcctl.sh estop` over ssh (homing: stack stopped; else legs off; the
Ready never stands it afterwards). "NOT CONFIRMED" → press again; then lift and tilt it or its power switch (no
gamepad on the floor; ssh by hand: `bash ~/fc-v1/robot/fcctl.sh estop`). A playing robot's **fall** or
latch pauses the match and stops every robot at once. **P** (pause), full time, a lost tag and a stale camera are
ordinary stops: the robots slow to zero over ~0.7 s. **Gamepad R3** = the E-STOP drop with no laptop or link (each robot
needs its own paired DualSense). The bridge also drops a robot tilted past 45°. Lie down STILL STANDING → R3 or support
it, never `down --force`. Pi side: [robot/README.md](robot/README.md).

## Checklist (both robots)

| # | Action | Pass | If it fails |
|---|---|---|---|
| 1 | Charged batteries in, Pis power-cycled (clears a stuck I2C bus). Corner tags on their raised mounts (0.311 m), field empty, stands ready | `ssh mts hostname -I` / `ssh pupper-red hostname -I` answer | Wait 1 min; [network](#network) |
| 2 | **Stage both** only when robot files changed: `bash fc/robot/stage.sh mts` and `… pupper-red`, then `bash fc/robot/sha_check.sh <host>`. After a Visitor hook change also `ssh <host> bash ~/fc-v1/robot/dispatcher/install.sh`. (Dec 1 night: both MATCH, 47 files; hook installed on both) | `MATCH`; install prints `"ok":true` | Read the diff; restage |
| 3 | Phone on its **USB cable** (0.5× lens), straight into the Mac. From **Terminal**: `fc/run.sh camera` (finds each robot's address by itself, at home or a venue). New site or camera moved: FIELD CAM **Fit field** (field empty, four corner tags; fits to the measured rectangle in `config/field.json`). **Edit goals** (L) only if a drawn goal mouth is off the real one | No `WARNING: the phone camera is WIRELESS`; banner names both robots, `(lan)`; fit error < 3 px (limit 6), lens ~101°, camera ~2.48 m; field lines on the real fence; eye ≥ 15 fps | `macOS refused the camera`: start from Terminal / allow Camera for it. `CAL SUSPECT` / `not calibrated: <reason>`: fix what it names, Fit field. Camera dropped: it reconnects by itself; replug if it keeps saying not connected |
| 4 | **Battery** on each card (idle only) | ≥ 25 % (below: the line is red and the Ready question says swap) | Swap; re-home on the stand |
| 5 | Each card says what to do; press its one button. Unknown: **Check**. PUT … ON THE STAND, THEN HOME: both on stands, **Home all** (one question, Enter). MOVE … TO THE FLOOR, THEN READY: both on the floor, **Ready all** | BLUE / RED IS READY (needs link acks); card: auth ok, loss ≤ 2 %, RTT p95 ≤ 120 ms | The card names the failed step. READY RAN, NO LINK: Wi-Fi / `udp_host`. Ready `imu` (exit 5) = at-rest tilt > 6°, robot left standing: lie it down keeping the stack (`python -m fc.ctl down <robot> --keep-stack`; this card's More has only Stack off), level on the stand, `ssh <host> bash ~/fc-v1/robot/fcctl.sh imu-level check` (needs the stack running; expect < 2°; else `imu-level` re-levels), then Ready |
| 6 | Play modes strip: **Pupper vs Pupper** (or Goalie / Offense / Human vs Pupper), **W**, **W**, then Start. K, P and the tiles need every playing robot READY | Every phase runs; calibration holds | Kickoff waiting (misread ball, or a halted / hidden robot within ~0.45 m of the other's spot): **P** starts now; note the stuck phase |
| 7 | **After a fall** the match pauses (BLUE DOWN, every robot stops). Card DOWN: on its belly or feet **G** (Get up; refused on its side: set it on its belly first), then **P**; or P = Resume without BLUE. The app missed a fall: More → **Mark fallen** (or G with nobody down: "Which robot fell?") | Robot READY again, match resumes | R3; Lie down + stack off, Home on the stand |
| 8 | Between slots: More → **Lie down** (stays homed; Ready stands it again). End: More → **Lie down + stack off** (card OFF: Home on the stand next time) | Lies down | STILL STANDING: R3 |

**Red, still to do** (once; R3 first, before two-robot play: [DEMO](DEMO.md#open-threads-to-dec-3) tests 0 and 11): pair its own DualSense on red (`bash ~/pupperv3-monorepo/robot/utils/pair_ps5_controller.sh`,
hold PS+Create; R3 must drop red, not blue); `ctl robotcal red` on the live camera; step fwd 0.8 facing east and west
(`ctl test step robot=red vx=0.8 --wait`): same-sign `heading_bias_deg` both ways → add the mean to
`eye_yaw_offset_deg` in `fc/config/robots/red.json`, repeat until < 5°.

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

**Once, before CODA:** put the CODA SSID in `config/venues.json` (replace `CODA-TBD`); `fc/run.sh net add "<SSID>"`
(password typed once, hidden, sent over ssh stdin, never logged); `fc/run.sh net prefer coda` → both robots print
`CODA 100, Stanford Visitor 90, TP-Link 80`.

**At the venue (2 min):** laptop on the venue network (never "Stanford": it blocks UDP to Visitor robots).
`fc/run.sh net status coda` (SSID, address, online, `-> control <addr> (lan)`); wrong network → `fc/run.sh net up coda`
(~10–30 s); then `fc/run.sh camera`. `(tailscale)` in the banner = laptop and robot on different networks:
fix before a match.

**Fallbacks, in order** (laptop joins the same network, then `fc/run.sh camera`):
1. `net up visitor` (laptop on **Stanford Visitor**; the hook on each robot presses the sign-in ACCEPT; by hand:
   `fc/run.sh net join "Stanford Visitor"`).
2. TP-Link router: `net up tplink`.
3. Robots online but no shared network: `camera --venue tailscale` (slower; fine for slow play).
4. A robot unreachable: Ethernet to the laptop + macOS Internet Sharing, `ssh pi@pupper-red.local` (blue
   `pi@mts.local`), `bash ~/fc-v1/robot/net.sh up "Stanford Visitor"` (or `status`, `radio-on`).

**Record each session:** run folder names, pass/fail, and what the summary misses (sounds, stumbles, fence touches).
Then update [STATUS.md](STATUS.md) and close items in [DEMO.md](DEMO.md#open-threads-to-dec-3).

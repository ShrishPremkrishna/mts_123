# Floor session runbook (blue = `mts`, red = `pupper-red`; current Dec 1)

Run every step from the UI (home `/`, Play `/play`); `/ops` and `python -m fc.ctl` are for tests outside the show.
Each run saves `fc/runs/<UTC>-<test>/`. Stop at the first failed step and fix it. Sessions ≤ 10 min, let the Pi cool
between them. Presets: **`play`** (`max_vx` 0.8, owner Nov 30; the app starts with it; do not raise it) and **`slow`**
(0.15 m/s, first motion after a change). Both carry walker cap 1.5, so switching needs no down + Ready. What to test
and the pass criteria: [DEMO open threads](DEMO.md#open-threads-to-dec-3).

**Stops** (know them first). **Space** = zero speed, legs on (pauses a match, score kept; a pause nobody resumes ends
the match after 3 min). **Esc / E-STOP** = signed burst, legs off, damped drop, latched until **Get up** (card button or
**G**; also pauses a match, score kept; "NOT CONFIRMED" → R3). **Gamepad R3** = the same drop with no laptop or link
(each robot needs its own paired DualSense). The bridge also drops a robot tilted past 45°. Lie down STILL STANDING →
R3 or support it, never `down --force`. Pi side: [robot/README.md](robot/README.md).

## Checklist (both robots)

| # | Action | Pass | If it fails |
|---|---|---|---|
| 1 | Charged batteries in, Pis power-cycled (clears a stuck I2C bus). Corner tags down, field empty, stands ready | `ssh mts hostname -I` / `ssh pupper-red hostname -I` answer | Wait 1 min; [network](#network) |
| 2 | **Stage both** when robot files changed: `bash fc/robot/stage.sh mts` and `… pupper-red`, then `bash fc/robot/sha_check.sh <host>`. **Dec 1 restage** also: `ssh <host> bash ~/fc-v1/robot/dispatcher/install.sh` on both (Visitor hook changed since the Nov 30 install) | `MATCH`; install prints `"ok":true` | Read the diff; restage |
| 3 | Phone on its **USB cable**, straight into the Mac. `fc/run.sh camera` at home (robots.json addresses) or `fc/run.sh camera --venue <name>` elsewhere. New site or camera moved: FIELD CAM **Fit field** (field empty, four corner tags) | No `WARNING: the phone camera is WIRELESS`; banner names both robots (`(lan)` with `--venue`); calib < 3 px, eye ≥ 15 fps | `CAL SUSPECT` / `not calibrated: <reason>`: fix what it names, Fit field. Camera dropped: it reconnects by itself; replug if it keeps saying not connected |
| 4 | **Battery** on each card (idle only) | ≥ 25 % (below: the line is red and the Ready question says swap) | Swap; re-home on the stand |
| 5 | Both on stands: **Home all** (one question, Enter). Cards say MOVE … TO THE FLOOR: both on the floor, **Ready all** | BLUE / RED IS READY; card: auth ok, loss ≤ 2 %, RTT p95 ≤ 120 ms | The card names the failed step; Ready `imu` (exit 5) = at-rest tilt > 6°: **Lie down + stack off**, `fcctl.sh imu-level check` on the stand |
| 6 | Play modes strip: **Pupper vs Pupper** (or Goalie / Offense / Human vs Pupper), **W**, **W**, then Start | Every phase runs; calibration holds | **P** to start; note the stuck phase |
| 7 | After a fall: on belly/feet **G** (Get up), then **P**; on its side lift it | Robot READY again, match resumes | R3; Lie down + stack off, Home on the stand |
| 8 | Between slots: **Lie down (stay homed)**. End: **Lie down + stack off** | Lies down | STILL STANDING: R3 |

**Red, still to do** (once): pair its own DualSense on red (`bash ~/pupperv3-monorepo/robot/utils/pair_ps5_controller.sh`,
hold PS+Create; R3 must drop red, not blue); `ctl robotcal red` on the live camera; step fwd 0.8 facing east and west
(`ctl test step robot=red vx=0.8 --wait`): same-sign `heading_bias_deg` both ways → add the mean to
`eye_yaw_offset_deg` in `fc/config/robots/red.json`, repeat until < 5°.

## Network

Two links: **ssh** (Home/Ready/Battery) goes to the robots.json host (Tailscale alias); silent for 3 s → `pi@<mdns>`,
then the venue address. **Control** (UDP 9870) goes over the room's Wi-Fi (`--venue` resolves each robot's address;
Tailscale is relayed and slower). `fc/run.sh net …` does both robots over ssh ([fcnet](tools/fcnet.py) →
[robot/net.sh](robot/net.sh)); venues and their order: [config/venues.json](config/venues.json). Change networks
before **Ready** (a switching robot loses its link; the bridge holds zero).

**Once, before CODA:** put the CODA SSID in `config/venues.json` (replace `CODA-TBD`); `fc/run.sh net add "<SSID>"`
(password typed once, hidden, sent over ssh stdin, never logged); `fc/run.sh net prefer coda` → both robots print
`CODA 100, Stanford Visitor 90, TP-Link 80`.

**At the venue (2 min):** laptop on the venue network (never "Stanford": it blocks UDP to Visitor robots).
`fc/run.sh net status coda` (SSID, address, online, `-> control <addr> (lan)`); wrong network → `fc/run.sh net up coda`
(~10–30 s); then `fc/run.sh camera --venue coda`. `(tailscale)` in the banner = laptop and robot on different networks:
fix before a match.

**Fallbacks, in order** (laptop joins the same network, then `--venue` with that name):
1. `net up visitor` (laptop on **Stanford Visitor**; the hook on each robot presses the sign-in ACCEPT; by hand:
   `fc/run.sh net join "Stanford Visitor"`).
2. TP-Link router: `net up tplink`.
3. Robots online but no shared network: `camera --venue tailscale` (slower; fine for slow play).
4. A robot unreachable: Ethernet to the laptop + macOS Internet Sharing, `ssh pi@pupper-red.local` (blue
   `pi@mts.local`), `bash ~/fc-v1/robot/net.sh up "Stanford Visitor"` (or `status`, `radio-on`).

**Record each session:** run folder names, pass/fail, and what the summary misses (sounds, stumbles, fence touches).
Then update [STATUS.md](STATUS.md) and close items in [DEMO.md](DEMO.md#open-threads-to-dec-3).

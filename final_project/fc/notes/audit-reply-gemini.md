# Reply to the Gemini audit (Dec 3, 2026)

> **Status:** Reply to an outside code audit (Gemini), written Dec 3, 2026, before the demo that evening. **Historical**: "today" below is that day; what it calls fixed is in the demo release (robot-side parts staged on both robots), and what it left open is in [DEMO.md](../DEMO.md#d-software).

Your audit of `fbb5b6b` was checked claim by claim against the code at `fa536f4` and against the Dec 2 floor logs
(`fc/runs/`). Evidence labels: **robot** = floor logs, **device-free** = code reading and small probes. Nothing here
was checked on a robot today. "Fixed today" = on `fc-v1` with tests, not yet run on a robot; "robot side" also needs
both robots restaged. Floor checks: RUNBOOK U27-U34.

**Overall:** the code reading is detailed and mostly accurate, and it found four things the first audit missed (the
disk write on the bridge's control thread, `net join` before `net up`, the shared pause button, the east goal edit).
The severities are too high: most "P0", "BROKEN" and "REGRESSED" labels are for behaviour that is intended, or that
the floor logs show to be small. Verdicts below: **Real**, **Partly** (mechanism right, size or cause wrong),
**Wrong**, **Closed** (already fixed).

## A. Jitter

| # | Your claim | Verdict | Evidence | What we do |
|---|---|---|---|---|
| A1 | Double fsync once a second on the bridge's control thread | Real | **robot**: `MUX LOST ... mux_stalled` ×4 and `no IMU message for 642 ms` on blue in 2 of 13 Dec 2 matches, the robot zeroed ~5 s while acks kept flowing. Not proven that the fsync is the blocking call. One stall does not lay the robot down (that part is wrong) | Fixed today, robot side: the write moves to a worker thread |
| A2 | 250 ms deadman double step; the laptop restarts its ramp at ttl + 0.10 | Partly | The step is real. The laptop rule was removed in `4afd73f`; an ack-only gap restarts nothing | Setting: `ttl_s` 0.4 on eduroam. A robot-side ramp: later |
| A3 | Post-shaper gait snap | Real, by design | The walker hard-switches at 0.5 m/s. **robot**: 12 snaps in 344 s, tilt ≤ 7.5° | Setting, owner's call: trot for the show |
| A4 | `vy` is cut after the rate limit and undoes the fence guard | Partly / Real | 0.30 → 0 in one tick is not reachable (worst 0.30 → 0.15 → 0). The fence part is real: kinematic probe, body at the fence line first in 24 of 49 approaches (trot: 1). Not seen on the floor | Trot removes it. The root fix (the guard caps what `shape` will pass) needs sim and floor time: later |
| A5 | Double deadband chatter in dribble line mode | Real | **robot**: 2-4 weak turn bursts per minute of carry | Fixed today (one line in `_head_db`) |
| A5 | `_turn_commit` reverses at once | Partly | A soft reversal (−0.2 rad/s after 5 ticks) | None |
| A5 | `dr_v` windup, 5× over-steer | Partly | 2× in the probe, only when nearly stopped, inside the lateral-acceleration cap | None |
| A5 | −8° yaw step at the fast gait; fast gait held through 75-109° turns | Real, deliberate / Partly | The step models measured drift; the hold needs an already-fast robot (**robot**: 12 held ticks in 344 s) | Gone in trot |
| A5 | Tilt throttle and `_sweep_guard` unshaped | Real, low reach | "TILT on" never appears in any run log | None |
| A6 | Yaw fusion snaps 96 % onto a tag | Real, intended | "A longer carry trusts the tag more" is the design. **robot**: p99 step after fusion 1.6-3.3° | None |
| A6 | Gyro stamped with raw RTT | Partly | 0-0.09 % of samples dropped on healthy Wi-Fi, ~6 % on a stalling one | None today |
| A6 | Red has no colour blob, no mount calibration | Real, small cost | **robot**: red unseen > 0.3 s in 0.1-1.0 % of ticks, max 0.94 s, never reached the stale stop | `robotcal red` is an untested floor step: owner's call |
| A6 | `App.state()` globs under the lock | Wrong on impact | Measured 0.17 ms mean, ~0.2 % lock duty | None |

## B. Homing and stand-up

| # | Your claim | Verdict | Evidence | What we do |
|---|---|---|---|---|
| B1 | Latch removed before the deactivation is proven → green READY on a limp robot | Partly: real, narrow | One spot is worse than you wrote: `fcctl.sh:1087` reads "no answer" as "legs off", so one press can end in READY. Needs rare failures | Fixed today, robot side. Operator rule: READY but limp = It fell, then Get up |
| B2 | Stand-up while an unlatched bridge publishes | Partly | The path exists; the laptop sends zero to a latched or idle robot | None |
| B3 | `rosq` creates fresh clients, exhausts 22 s, reports "nothing moved" | Partly | The clients share one node (no fresh discovery); a None is retried. Costs one re-press | None |
| B4 | Boot auto-home at speed cap 0.49 | Real if the boot service is installed | README says it is not; unverified on the Pis | Check on both robots: status `boot` is null |
| B5 | `stock.sh` scrapes "Loaded"; orphan lockout | Mostly wrong | The trap needs the launch leader to die while its children survive; recovery is a power cycle | None |

## C. Fences and goalposts

| # | Your claim | Verdict | Evidence | What we do |
|---|---|---|---|---|
| C1 | The keeper sweep drives the ball straight into the post; the keeper parks | Partly | The ball slides round the post, not into it. The parked keeper is real: 10-15 s at exactly zero in the probe, because the Coach gives the ball to an attacker the keeper's body blocks | Not built. Owner's direction: the striker pushes a ball at the post in (C3); the keeper keeps pushing a ball on its own end fence to the corner, where the referee may clear it. The keeper standing at zero stays open (DEMO (f) 6) |
| C2 | Own end fence: an 18 cm dead band beside the corner | Real, and wider | A pocket at all four corners: ball centre within ~0.32 m of the side fence and ~0.38 m of the end fence. "Zero feasible directions" is right in effect | Not changed. `corner_gap_m` 0.05 → 0.23 (the pocket becomes the clean corner hold the referee may clear) is a bench setting to try if a robot circles there |
| C3 | Attacked end fence: a ball outside a post is pressed into the fence | Real for the fence | Probe: continuous press at 41-74° into the fence. A ball against the inside of a post goes in (not a stall) | Built today, on in the play preset, floor decides (RUNBOOK U32, U33): `end_along` 1 pushes it along the end fence toward the mouth; `aim_cone_deg` 45 keeps a close-in aim within 45° of straight-in. 0 = the old aim |
| C4 | East goal edit +7 cm: east corners never latch, body 4 cm into the fence | Real arithmetic | The edit moves the goal line and the end fence together | Procedure at the venue: Fit field, Reset goals, nudge ≤ 2 cm. Decoupling: later |

## D. Your "status of recent fixes" table

| Row | Verdict | What we do |
|---|---|---|
| E-STOP over ssh "BROKEN": stale confirmation | Real, narrow. A worse path: an old unconfirmed press was resent during any later Get up and dropped the robot at its end | Fixed today |
| No escalation from UDP to ssh | Real: a bridge that died < 1 s before the press left 3 s of UDP only | Fixed today (an unconfirmed press goes over ssh after ~1 s) |
| E-STOP during homing wastes 15-20 s | Partly: homing takes ~3.7 s and ends first | None |
| Orphan unlatched bridge after `_ready_kill` | Wrong: the latch is written before the kill | None |
| Bridge fixes not staged; `r3.times` race; standing robot shown HOMED | Real; negligible; cosmetic (the offered Ready is the right recovery) | Restage; race fixed as a free rider |
| NO CAMERA pause on Resume | Partly, benign: one extra click when the camera truly lost the robots | None |
| Link loss in goal / celebrate never pauses | Closed by the 5 s rule in `54a9a38`; that rule's own wart (Resume during a Get up re-pauses once) is fixed today | — |
| One-screen UI "BROKEN" | Shared key: real. Lost toasts: partly (the likelier cause is an automatic Check hiding a failed Home / Ready). Warn style: real | All three fixed today |
| Dribble ramp, `vy_vx_max`, `spin_deg`, yaw fuse "REGRESSED" | Overstated; see A4-A6 | — |
| `aim_open_m` / `gk_lag_s` | Partly: game quality. The jockey ↔ keeper switch has one threshold (0 flips on the floor) | Later |
| `opp_push_v` collision risk | Real: **robot** centres down to 0.30 m, tilt ≤ 18°, no fall. Off risks the 60 s stall it fixed | Owner's call; none today |
| Blind-goal hold; ball pick races | Bounded at ~9 frames; idle-only ops | None |
| Multi-address link; eduroam + power save | Sound, agreed | — |

## E. Fail-safes

| # | Your claim | Verdict | What we do |
|---|---|---|---|
| E1 | `_decide` ignores running robot ops | Real, low | Lie down now asks first |
| E2 | `fc_lie_down` never re-sends the switch | Real, fails safe (press again) | None |
| E3 | IMU guards inactive with zero samples | Real, gated: Ready refuses the stand without an IMU reading | None |
| E4 | 10° lean for 2 s latches `imu_tilt`; Get up refuses | Real, low: the card then leads with Re-arm. **robot**: no such latch all day | None |
| E5 | `fc.ctl` aborts on a fallback host | Real | Fixed today (compares the op's seq) |

## F. Operator screen

| # | Your claim | Verdict | What we do |
|---|---|---|---|
| F1 | PAUSE / RESUME / GO NOW share one key | Real (reproduced in node) | Fixed today: distinct keys, and a click is ignored for 0.5 s after the button changed by itself |
| F2 | Lie down: no question, no guard, double click | Real (the Pi's lock refuses the second run) | Lie down asks first |
| F3 | `runAction` drops result toasts | Partly | Fixed today (waits for its own seq; no automatic Check over a failure) |
| F4 | No preset or gait shown; `match_s` 90 | Real | Owner's call; one click on + today |
| F5 | It fell toast race; pause panel text; ball-error crash; match length jumps; stale "FIELD CAM panel" | Real, small | Fixed today |
| F5 | Disabled tooltips; Enter toast; pick not cleared | Real, harmless | None. `pointer-events:none` stays: those handlers have no guard of their own |

## G. Network and camera

| Your claim | Verdict | What we do |
|---|---|---|
| No Wi-Fi watchdog anywhere; skip custom failover | Real | Agreed |
| Restage before `net add --eap` | Real | In the procedure |
| `net join`, not `net up`, for the first eduroam join | Real: `net up` raises the priority before the login is proven | Procedure changed: add → join one robot → verify → prefer |
| Launching without `--venue eduroam` breaks the link | Partly: it works after 2.5 s but sends to three addresses forever and blue's POV is dead | Launch with `--venue eduroam` |
| A wireless iPhone outranks a USB webcam | Real (and right when the overhead camera is the iPhone on its cable) | Confirm the terminal line `[eye] camera 'phone' -> <device> 1920x1080` |
| A 4:3 webcam crashes in an infinite loop | Wrong: it is refused cleanly with a message, the app stays up | None |

## Your fix tiers

- **Tier 0.1** (bridge stalls, deadman): the worker-thread save is built; `ttl_s` 0.4 is a venue setting; the
  robot-side ramp is not for today. `r3` lock: done as a copy before iterating. Fail-closed IMU guard: not today.
- **Tier 0.2** (delete the gait snap, joint `vx`/`vy` scaling, `dr_v`, `_turn_commit`, `dribble_line_deg`): only the
  deadband fix is built. The rest changes motion on every command with no floor time; trot covers most of it.
- **Tier 0.3** (fence and goalpost rewrites): two small aim rules built (C3); the rest not; see C1-C4.
- **Tier 0.4** (`fcctl`, `rosq`, `app.py`): built: the Get up fail-open, the stale E-STOP resend, the ssh escalation,
  the link-pause wart. Not built: parking the bridge before the stand, skipping lie-down in `cmd_stop`, `rosq` client
  reuse, the `_decide` gate.
- **Tier 0.5** (UI): built, except removing `pointer-events:none`.
- **Tier 2** (skip today): agreed on every line.

## Your test plan

Adopted. Two corrections: step 4's "< 35 s Get up" and step 8's "3.5-4.0 minutes from OFF" are not achievable with
a cold Home inside the window (Home 30-45 s + Ready ~30 s per robot); enter the window READY. Step 7's five ball
spots are the right ones; spots 3 and 4 are run as "observe and time" (RUNBOOK U32, U33).

## After your review of this reply (Dec 3, later)

Checked against the code; fixed on `fc-v1` the same day (device-free, tests):

- **`end_along_deg` never pushed "15° off the fence"**: right. `_feasible_dir` rejects every push away from the
  attacked goal line, so any value gave the same push: parallel, or 10-20° into the fence for a ball too close to
  stand beside (old aim at the same spots: 32-37°). Now an honest switch, `end_along` 0 / 1, and the test checks the
  final direction for both teams.
- **It fell waited for a pause before the stop**: right, our regression. It sends the stop alone; the app's latch
  pauses the match.
- **The re-latch was incomplete**: right. `ready_fail` now puts the latch back on every exit between the latch archive
  and the confirmed legs-off (needs a restage).
- **An E-STOP still travelling over ssh could land on a newer Get up** (Codex): right. Get up / Ready is refused
  until that stop has ended.
- **Command timeout**: right on substance. After a 0.25-1.0 s gap the robot stops, then steps straight back to
  speed; `ttl_s` 0.4 is a trade-off, `params.json` still says 0.25, and the screen's "0.25 s" is fixed text. The
  root fix is a ramp on the robot after its own timeout: open.
- **Our "wrong" verdicts**: the 4:3 webcam is retried forever with a backoff (the app stays up; not "refused
  cleanly", not a crash); the orphan-bridge race is very narrow, not impossible. The "tilt <= 7.5°" figures are
  samples about 0.5 s apart (not re-checked), not a peak bound.
- **Owner's calls, not ours**: entering the window READY, "observe and time" at the posts, trot, `ttl_s`.

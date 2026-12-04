# Reply to the Codex audit (Dec 3, 2026)

> **Status:** Reply to an outside code audit (Codex), written Dec 3, 2026, before the demo that evening. **Historical**: "today" below is that day; what it calls fixed is in the demo release (robot-side parts staged on both robots), and what it left open is in [DEMO.md](../DEMO.md#d-software).

Your audit of `fbb5b6b` was checked claim by claim against the code at `fa536f4` and against the Dec 2 floor logs
(`fc/runs/`). Evidence labels: **robot** = floor logs, **device-free** = code reading and small probes. Nothing here
was checked on a robot today. "Fixed today" = on `fc-v1` with tests, not yet run on a robot; "robot side" also needs
both robots restaged. Floor checks: RUNBOOK U27-U34.

**Overall:** your mechanisms are right and your severities are measured. Seven of nine findings hold as written. One
has no effect in practice (match clock), one was already fixed (hover). What the audit could not see without the
floor logs is how often each thing happens; that is what the "Evidence" column adds.

## Findings

| # | Your claim | Verdict | Evidence | What we do |
|---|---|---|---|---|
| 1 | Gait selection snaps 0.45 ↔ 0.60 past the acceleration limit and can lift a guard-limited 0.55 back to 0.60 | Real, by design | The walker hard-switches gait at 0.5 m/s, so the speed jumps there either way; the snap keeps the command out of the band. **robot**: 12 snaps in 344 s, tilt ≤ 7.5° after each. The lift is at most +0.075 m/s for ~4 ticks | Setting, owner's call: `gait_mode=trot` for the show (removes the snap, the lift and finding 3's fast-gait part). The single final output stage you propose is right; not today |
| 2 | 0.25 s deadman: stop, then an abrupt restart; freshness is measured from receipt | Real | A 0.3 s gap gives zero for ~0.1 s, then straight back to speed. **robot**: 998 such blips at ≤ 0.45 m/s in one 10 min run, no fall; no data at 0.8 m/s | Setting: `ttl_s` 0.4 on eduroam (removes ~55 % of blips on the Dec 2 gap distribution; costs 0.32 m of blind travel on a real loss instead of 0.2 m). A receiver-side ramp and a command age bound are new robot-side logic that cannot be floor-tested today: later |
| 3 | The fence guard ignores rotation | Real | Probe: pivoting from the allowed 0.14 m, the body corner ends 6.8 cm past the fence line (with the conservative body size). A scrape, small fall risk | Later. The fix couples turn and sidestep on every command, and sideways + turn is the pattern that rolled a robot on Nov 30. On the floor list (RUNBOOK U13) |
| 4 | The keeper cannot extract a ball at its post / goal line | Partly | The net-clearance rejection you found applies only within 1.2 cm of the line. The main cause: the keeper is not behind the ball, and the Coach hands the ball to the attacker, whose path the keeper's body blocks. Keeper commands exactly 0 for 10-15 s in the probe | The keeper side is not built (open: DEMO (f) 6). Built today from the striker's side, floor decides (RUNBOOK U32, U33): a ball on the attacked end fence beside the post is pushed along it toward the mouth, and a close-in aim stays within 45° of straight-in, so a ball at a post is pushed over the line. Your caution stands: "no referee at the posts" is unverified |
| 5 | A failed celebration retreat still spins, unguarded | Real | Also: the step-in stops 5 mm short of its own "inside" test, so the 3 s timeout is the normal path | `celebrate_style` set to none (a plain goal pause). The code issues stay open in DEMO |
| 6 | No bridge supervision during the stand; an internally stopped walker stays "active" | Real | Window ~10-15 s (worst ~40 s) with only the ssh E-STOP (2-5 s) and the gamepad R3. One path ends in READY on a limp robot | Fixed today on the robot side: Get up / Ready no longer accept "no answer" as "legs off" and keep the latch when the re-arm fails. Starting the bridge before the stand changes IMU-fault behaviour mid-stand: later. Operator rules in the RUNBOOK |
| 7 | A browser failure says the robots stopped and covers the stop buttons | Real | The overlay shows on any failed `/state` (also when the app is alive); a hung app showed no overlay at all | Fixed today: the stops stay clickable above the overlay, the text says what is known, a hung app counts as "no answer" |
| 8a | The match clock counts ticks, so 120 s could take 180 s | Mechanism real, no effect | **robot**: 13 matches at 1.0000-1.0006 wall seconds per clock second (worst 0.1 s in 300 s). The loop sleeps to absolute deadlines | None |
| 8b | Cold Home and Ready do not fit the window | Real | Estimates from the code's waits: Home 30-45 s, Ready ~30 s, Get up 30-45 s, re-home 2-2.5 min | Procedure: enter the window with both robots READY |
| 9 | Hovering Home / Ready removes the button | Closed | — | Fixed in `54a9a38` (the status check runs on the click) |

## Your tables

- **Recent-fix assessment:** agreed on every row. Additions: the bridge fixes are not on the robots until the
  restage; `shot_vx` 0 was confirmed inert by a probe.
- **Click-only coverage:** agreed; every control on `/` was traced button → op → handler. The keyboard-only Drive is
  on the test bench, not the operator screen. After an operator E-STOP the card now leads with Get up (`fa536f4`).
  Launch, staging and Wi-Fi enrollment stay terminal steps; agents run them, the owner types only the eduroam
  password.
- **Eduroam and Visitor:** agreed in full, including "skip custom failover". Two of your points changed our
  procedure: `net up` has no rollback (we now add, `net join` one robot, verify, then `net prefer`), and `net join`
  reports ok behind a portal (we read `online` and the Tailscale state instead).

## What the audit missed

- **robot**: the bridge's control thread froze for 0.7-1.9 s in 2 of 13 Dec 2 matches (blue only; the robot was
  zeroed for ~5 s mid-dribble while the link kept acking). Prime suspect: a durable state-file write once a second on
  that thread. Fixed today on the robot side (the write moves to a worker thread).
- A defender that shuffled in place and twitched its heading (single-threshold hold and turn rules; **robot**: 37-120
  bursts a match). Fixed in `54a9a38`.

## Your physical checklist

Adopted, with one change of order: network first (nothing else can be tested without it), and the goalpost gate
(your item 7) is run as "observe and time", not pass / fail (RUNBOOK U32, U33).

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

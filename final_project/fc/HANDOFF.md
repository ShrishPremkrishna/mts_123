# Pupper FC handoff

Read this first, then [AGENTS.md](../../AGENTS.md) (rules: git, docs, robot safety). Updated Dec 1, 2026 (night).

## Project

- Two Stanford Pupper quadrupeds play a 1v1 soccer exhibition, live, on Thu Dec 3, 2026 (CS123 final, CODA).
- One laptop process: overhead phone camera → AprilTag field + robot/ball tracking → brain + Coach (roles) → signed
  UDP at 30 Hz → small Pi bridge → each robot's stock RL walker. The operator drives everything from the web UI.
- Robots: `blue` = host `mts`, tag 10; `red` = host `pupper-red`, tag 11 (clone of mts). Owner and operator: Shrish.

## Objectives (in order)

1. **No falls on stage.** Softer driving landed Dec 1 (`play` preset 0.8 m/s, gentle turns); prove it on the floor.
2. **Reliable setup and show from the UI**: Home all → Ready all → Pupper vs Pupper, ~3 min match in a 5-min slot.
3. **Network that just works**: CODA router → Stanford Visitor (auto sign-in) → owner's TP-Link → Tailscale.
4. **Fallback ready**: a film of a good 1v1, then a one-Pupper game (Human vs Pupper tile).
5. ≥ 2 goals per game; nobody visibly driving; fails safe.

## Ground truth (owner, Dec 1 night) — wins over any other doc, note or sim

- **Floor results decide.** The sim is not trusted; it is a quick sanity check only. Get real runs from the owner fast.
- **Field:** the size is per site (the camera fit measures it). Measurements are between **corner-tag centres** (the tag
  centres sit on the field corners). The corner tags are **raised**: `eye_field_tag_height` 0.311 in params.json is
  right. Goal mouth **1.27 m**. Current site (owner-confirmed Dec 1): **3.25 × 2.87 m** between tag centres, mouth 1.27 m (config/field.json). Fit field uses this rectangle (`eye_fit_measured_field` true): the free tag survey mis-sized the field and picked 93° / 2.78 m; the measured fit on the floor Dec 1 night: lens 101.5°, camera 2.48 m (taped 2.46), 2.5 px.
- **Camera:** phone on the **0.5× lens**; the phone's height can be changed as needed.
- **Reversing is allowed** when it does something. The problem was useless forward/back jitter (84 per min Dec 1).
- **Goal target** (≥ 2 per game) stays as is; judged on the floor, not in the sim.
- **Run folders** before Dec 1 night were deleted on purpose (disk space); new runs start tonight.
- Ground truth is updated here as the owner gives it.

## Current state (Dec 1 night)

- **Robots (robot):** staged, `sha_check` MATCH (47 files) on mts and pupper-red; Visitor hook installed on both.
- **Camera (robot, observed):** phone on USB, 0.5× lens; Fit field on the measured rectangle (raw field.json, not the
  goal-edited field): lens 101.5°, camera 2.48 m (taped 2.46), fit error 2.5 px, overlay on the real fence, no visible
  bowing. Fit limits 6 px. Start `fc/run.sh camera` from Terminal: a camera refusal now stops with a message.
- **Brain (sim / device-free):** one boundary model (fence segments + open goal mouths; near a fence the body is an
  oriented footprint, Dec 2); bodies ≥ 6 cm apart; Coach 2 tasks. Guards only cap speed toward an obstacle, never add a
  reverse (the fence push-away made 27 of 53 reversals/min), and they trim the output, not the dribble's own speed
  plan (Dec 2). No stuck-escape back-off (deleted Dec 2).
- **Motion safety (device-free / sim):** a lost robot stays an obstacle 4 s (`opp_keep_s`), in the Coach's plan but
  never attacking. Kickoff / celebrate / warm-up walks at `play.WALK_VX` 0.35 under the guards. Link `zeroed` → ramp
  restarts from zero. **Instant** stops: Space, Esc, Mark fallen, halts, no link, fall / E-STOP pause (all robots),
  step/deadman edge abort, mode switch. **Ramped** (~0.7 s from 0.8): full time, P pause, tag lost, camera stale.
- **UI (device-free + dry-run):** robot card states UNKNOWN (Check) → OFF (Home, on the stand) → HOMED (Ready, on the
  floor) → READY; DOWN (Get up / G; Re-arm for IMU); ERROR (Check again); BUSY. One primary button, More, E-stop. A
  playing robot's fall pauses the match (G, then P; or "Resume without BLUE"); Mark fallen = E-STOP for a fall the app
  missed; K / P / tiles need READY (link acks); an E-STOP after a confirm cancels the command.
- **Run summary** per robot (ctl prints it): `vx_rev_per_min`, `vx_rev_useless`, `tilt20_frac`, `tilt_max_deg`.

## Test next (floor, in this order)

1. Restart the app **from Terminal** (`fc/run.sh camera`); Fit field passes (RUNBOOK step 3).
2. **Robot-card walk-through on blue** (preset `slow`, R3 in hand): stack off → OFF, Home → HOMED → on the floor
   Ready → READY → Lie down → K refused → Ready → Start Human vs Pupper → Space, P → Mark fallen pauses "BLUE DOWN" →
   on its side G refused → flat G stands → P resumes → Esc: STOPPED stays latched → restart the app with the robot
   standing: READY, no Home → Lie down + stack off → OFF. Note anything confusing.
3. **Pupper vs Pupper** at `play` 0.8, 10 min (red's own R3 first: DEMO test 0). Read the run summary: 0 falls,
   `tilt20_frac` < 0.005, `vx_rev_per_min` and `vx_rev_useless` vs the 84/min baseline (DEMO test 1).
4. **Motion checks:** cover the keeper's tag ~3 s: the attacker stops ≥ 0.45 m away and the keeper stays DEFEND;
   kickoff walks calm (~0.35 m/s) and stops short; block Wi-Fi < 1 s: gentle restart, no jump; full time or P slows
   over ~0.7 s, Space stops dead.
5. Anything fails: keep the run folder, find the cause in its events.jsonl / video, fix it, re-test. No sim sweeps.

Open threads, physical tasks and decisions before Dec 3: **[DEMO.md → Open threads to Dec 3](DEMO.md#open-threads-to-dec-3)**.

## Where to look

| Need | File |
| --- | --- |
| What works, how verified (robot / device-free / sim); what is NOT floor-tested | [STATUS.md](STATUS.md) |
| Plan, owner decisions, the ONE open-threads list (tests, hardware, decisions) | [DEMO.md](DEMO.md) |
| Floor procedure, stops, network card | [RUNBOOK.md](RUNBOOK.md) |
| App, UI, presets, CLI (`fc.ctl`), network commands | [README.md](README.md) |
| Robot side (fcctl, bridge, IMU driver, staging) | [robot/README.md](robot/README.md) |
| Design notes and sim numbers | [notes/](notes/) (brain.md, imu-filter.md, …) |
| Dated checkpoint: owners, access (points back here) | `python3 foundation/scripts/session_status.py` |
| Code | `brain.py` (decisions, `shape()` limits), `app.py` (loop, ops, show flow), `eye.py` (camera), `ui/`, `robot/` |

## Principles

- **Root cause, not patches.** Break a symptom down by cause from floor logs, fix why it broke; any stopgap (rate
  limit, hold, hysteresis) is a flag that defaults off.
- **First principles, on the floor.** Find the mechanism in logs, run folders and video → one principled fix → test
  it for real → next. Don't sweep sim variants (Dec 1: hours lost); a sim run is only a quick sanity check.
- **Simplicity.** Deletions over rewrites; reuse what exists; no new layers, modes or params without a measured gain.
  Owner dislikes bloat and preset layering.
- **Adversarial verification.** Don't trust claims (including agents' and docs'): check code and data. Label every
  claim robot / device-free / sim. Say plainly what is untested.
- **Safety first.** Robots never fall or move unexpectedly; Ready never homes; an operator E-STOP never auto-clears.
- **Freeze as a principle, not a lock.** Anything changed after the last good rehearsal gets rehearsed again.
- **Keep the repo clean and current.** Update STATUS on capability changes; close threads in DEMO; no stale docs.
- **Commits are Shrish's**: no AI attribution. Commit to `fc-v1`; fast-forward `main` after the full suite passes.

## How to work here

- Orchestrate: focused subagents with disjoint file ownership; Fable for reviews/audits, Opus (high) for building.
  Every safety-path change gets an independent review.
- The owner runs all physical tests; agents prepare software, sim and the exact floor checks.
- Test: `cd final_project && ../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests`
  (837 passed Dec 1 night; two wall-clock sim tests may flake under load: rerun alone). When robot files change: `fc/robot/stage.sh mts` and
  `fc/robot/stage.sh pupper-red`, then `fc/robot/sha_check.sh` each.
- Communicate with the owner short and plain; explain the "why"; push back when the evidence says so; when he says
  "let's talk", discuss — don't build.

# Pupper FC handoff

Read this first, then [AGENTS.md](../../AGENTS.md) (rules: git, docs, robot safety). Updated Dec 1, 2026.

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
  right. Goal mouth **1.27 m**. Current site (owner-confirmed Dec 1): **3.25 × 2.87 m** between tag centres, mouth 1.27 m (config/field.json). Fit field uses this rectangle (`eye_fit_measured_field` true): the free tag survey mis-sized the field and picked 93° / 2.78 m; the real pixels fit 104° / 2.41 m at 1 px.
- **Camera:** phone on the **0.5× lens**; the phone's height can be changed as needed.
- **Reversing is allowed** when it does something. The problem was useless forward/back jitter (84 per min Dec 1).
- **Goal target** (≥ 2 per game) stays as is; judged on the floor, not in the sim.
- **Run folders** before Dec 1 night were deleted on purpose (disk space); new runs start tonight.
- Ground truth is updated here as the owner gives it.

## Current state (Dec 1 night, main = fc-v1)

Landed since the last floor session — all **sim / device-free only, not yet on the floor**:
- **Brain:** one boundary model (fence keep-off `wall_margin_m` 0.20; goal mouths open, robots up to 4 cm past the
  line; body 8 cm off posts/nets); robots ≥ 6 cm apart in every role; dribble walks 9 cm beside the ball
  (`dribble_side_m`); guards only cap speed (never reverse — the fence push-away caused 27 of 53 reversals/min);
  calm hold sized from the measured 0.3 s loop delay (gain 2, 5 cm deadband); Coach 2 tasks (attack / defend);
  deleted wall-wait, challenge, long shots; `vx_reversal_hold_s` stopgap flag exists, default off.
- **Referee:** a goal = whole ball behind the line, entered through the mouth (replays: 0 → 2 real goals).
- **Camera:** raised corner tags (`eye_field_tag_height` 0.311 in params.json); measured-rectangle fit available
  (`eye_fit_measured_field`, needs field.json = measured 3.25 × 2.87 m — not committed: some tests read field.json);
  fit limits 6 px for the 0.5× lens. `config/eye_cal.json` (local, gitignored) holds the current fit.
- **UI:** field lines (F), Edit goals (L, arrows, Enter), orange/purple ball + radius on the camera card, one
  question at a time, Home all / Ready all, Battery. **Robot code** unchanged since Dec 1 (staged on both robots).

## Test next (floor, in this order)

1. `fc/run.sh camera` → Fit field (all 4 corner tags visible) → Edit goals: put each goal line on its real mouth.
2. Home all (stand) → Ready all (floor) → Pupper vs Pupper, 10 min: 0 falls, no robot contact, robots reach fence
   balls and the goal mouth, keeper steps onto its line; goals counted on the scoreboard.
3. Watch: forward/back chatter (should be far below the Dec 1 84/min), dribble keeps the ball beside the nose.
4. If anything fails: record the run folder (`fc/runs/<id>`), find the cause in its events.jsonl/video, fix the
   cause, re-test. No sim variant sweeps.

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
| Dated checkpoint: owners, access, next actions | `python3 foundation/scripts/session_status.py` |
| Code | `brain.py` (decisions, `shape()` limits), `app.py` (loop, ops, show flow), `eye.py` (camera), `ui/`, `robot/` |

## Principles

- **First principles.** Find the mechanism before the fix: read the logs, run folders and video; measure.
- **Root cause, not patches.** Fix why it broke (e.g. fsync the state file, don't just delete it).
  Break a symptom down by cause from floor logs before fixing; any stopgap (rate limit, hold, hysteresis) is a
  flag that defaults off, used only when truly necessary.
- **Iterate on the floor.** Root-cause the issue from floor logs → one principled fix → test it for real → next.
  Tight cycles. Don't sweep sim variants (Dec 1: hours lost to that); a sim run is only a quick sanity check.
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
  (one timing test may flake under load — rerun alone). Before a floor session: `fc/robot/stage.sh mts` and
  `fc/robot/stage.sh pupper-red`, then `fc/robot/sha_check.sh` each.
- Communicate with the owner short and plain; explain the "why"; push back when the evidence says so; when he says
  "let's talk", discuss — don't build.

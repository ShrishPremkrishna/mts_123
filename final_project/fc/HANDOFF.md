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
- **Iterate.** Smallest change → test (sim, then floor) → measure → next. No big one-shot builds.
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

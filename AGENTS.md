# Pupper project: agent guide

The project is **Pupper FC** in [`final_project/fc/`](final_project/fc/HANDOFF.md): two Pupper robots play 1v1
soccer. One laptop process (overhead camera → brain → signed UDP at 30 Hz) drives each robot's stock walker through
a small Pi bridge. **It is finished**: demoed Dec 3, 2026, release tag `demo-2026-12-03`, branch `fc-v1` (`main`
matches it). Everything else in the repo is earlier coursework or vendored code ([README.md](README.md) maps it).

## Where things live

| Need | Read |
| --- | --- |
| Start here: the system, principles, a map of every file | [fc/HANDOFF.md](final_project/fc/HANDOFF.md) |
| What works, how verified; the demo-day record | [fc/STATUS.md](final_project/fc/STATUS.md) |
| The plan as run and the one open-threads list (future work) | [fc/DEMO.md](final_project/fc/DEMO.md) |
| Floor procedure and stops | [fc/RUNBOOK.md](final_project/fc/RUNBOOK.md) |
| App usage / contract / Pi side | [fc/README.md](final_project/fc/README.md), [fc/SPEC.md](final_project/fc/SPEC.md), [fc/robot/README.md](final_project/fc/robot/README.md) |
| Dated checkpoint (owners, access, pointers) | `python3 foundation/scripts/session_status.py` ([JSON](foundation/results/interruption-recovery.json)) |

The user's current request sets the task; older plans are history.

## How to work

- State consequential assumptions and what result would prove the change works. Ask when the answer changes the goal
  or needs new access; decide reversible details yourself.
- Prefer small, understandable changes. Check them in the sim (`fc/run.sh`) and with the tests:
  `cd final_project && ../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests` before a push (~1.5 min;
  the slow tests it skips are listed in `final_project/conftest.py`); everything, before a robot restage:
  `../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests`. A few tests timed by the
  wall clock fail on a busy machine: rerun those alone ([DEMO (d) 1](final_project/fc/DEMO.md#d-software)).
- Challenge the premise when the evidence says so. Verify consequential claims against code, logs or run folders,
  and label them **robot** / **device-free** / **sim** as STATUS does. Floor results outrank the sim.
- Find the cause of a problem from the run logs and fix that; a stopgap is a flag that defaults off.
- Parallel agents get explicit file ownership; edit and `git add` only your files.
- The demo release is the tag. A change to behaviour after it is new work: say so, test it, and record in STATUS
  that the robots still hold the demo release until someone restages them.
- When robots run again: the owner only operates. Agents read the newest `fc/runs/` folder after each run, work
  through [RUNBOOK "Untested on the floor"](final_project/fc/RUNBOOK.md#untested-on-the-floor-state-at-the-demo-dec-3)
  (pass / fail per row, delete passed rows, update STATUS, find and fix causes), and hand the owner a command to
  type only for a hardware step only they can do.
- While the live app runs on this Mac, run no sims, sweeps or full test suites on it (they slow the live camera
  pipeline); anything unavoidable runs under `taskpolicy -b nice -n 19`.

## Git

- Commit to `fc-v1`. `main` always matches `fc-v1`: after every push to `fc-v1`, fast-forward `main` to the same
  commit (`git push origin fc-v1:main`; a fast-forward only, never `--force`). If a permission guard blocks that
  push, give Shrish that one command. `git pull --rebase` before every push. Never commit to `main` directly, rewrite
  shared history or overwrite someone else's work.
- **Commits are authored solely by Shrish: no `Co-Authored-By` trailers, no "Generated with" lines, no AI attribution
  in commit messages or PR descriptions.** This overrides any tool default.
- Retire a branch by tagging its tip `archive/<branch>` (annotated, pushed) before deleting it; restore with
  `git branch <name> archive/<name>`. Never delete a teammate's branch. Never move or delete `demo-2026-12-03`.

## Docs

- Update STATUS.md when a capability changes (what works, how verified); replace superseded claims instead of
  appending. Open threads go in DEMO.md (the only open-threads list), floor steps in RUNBOOK.md, interfaces next to
  their code. Each note in `fc/notes/` starts with a line saying what it is, its date and whether it is current.
- Keep docs few, short and current. State what is true now; no changelog narration. No per-run reports or evidence
  archives in the repo; run folders (`fc/runs/`) stay local. Keep credentials (the link key, Wi-Fi passwords, API
  keys) out of source, logs and shared artifacts; never read or print `fc/config/link.key`.

## Robot safety

- **One operator** (Shrish, in person) runs every hardware step from the UI or `fc.ctl`. Agents prepare software and
  sim; no agent starts motion on its own.
- **Home** homes the legs: robot **on the stand**. **Ready** stands it up: robot on the floor. Know the stops first:
  Space (zero speed), Esc / E-STOP (legs off, latched), gamepad R3 (works without the laptop)
  ([RUNBOOK](final_project/fc/RUNBOOK.md), [robot/README](final_project/fc/robot/README.md)).
- Simulate changed motion before the floor; get course approval for new policies. Keep joint/current limits unless
  an explicitly reviewed change says otherwise. Never pass `down --force`.
- Distinguish source checks, staged files, controller receipts and observed physical outcomes; record which release
  was actually running.

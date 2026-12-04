# Pupper project: agent guide

Current work is **Pupper FC** in [`final_project/fc/`](final_project/fc/README.md), branch `fc-v1`, demo Dec 3, 2026.
One laptop process (overhead camera → brain → signed UDP at 30 Hz) drives each robot's stock walker through a small
Pi bridge. Everything else in the repo is earlier coursework or historical ([README.md](README.md) maps it).

## Where things live

| Need | Read |
| --- | --- |
| Start here: project, objectives, principles | [fc/HANDOFF.md](final_project/fc/HANDOFF.md) |
| What works, how verified | [fc/STATUS.md](final_project/fc/STATUS.md) |
| The plan and the one open-threads list | [fc/DEMO.md](final_project/fc/DEMO.md) |
| Floor procedure and stops | [fc/RUNBOOK.md](final_project/fc/RUNBOOK.md) |
| App usage / contract / Pi side | [fc/README.md](final_project/fc/README.md), [fc/SPEC.md](final_project/fc/SPEC.md), [fc/robot/README.md](final_project/fc/robot/README.md) |
| Dated session checkpoint (owners, access, pointers) | `python3 foundation/scripts/session_status.py` ([JSON](foundation/results/interruption-recovery.json)) |

The user's current request sets the task; older plans are history.

## How to work

- State consequential assumptions and what result would prove the change works. Ask when the answer changes the goal
  or needs new access; decide reversible details yourself.
- Prefer small, understandable changes. Check them in the sim (`fc/run.sh`) and with the tests:
  `cd final_project && ../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests` before a push (~1.5 min;
  the slow tests it skips are listed in `final_project/conftest.py`); everything, before a robot restage:
  `../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests`.
- Challenge the premise when the evidence says so. Verify consequential claims against code, logs or run folders,
  and label them **robot** / **device-free** / **sim** as STATUS does.
- Parallel agents get explicit file ownership; edit and `git add` only your files.
- During floor sessions the owner only operates. Agents read the newest `fc/runs/` folder after each run, work through
  [RUNBOOK "Untested on the floor"](final_project/fc/RUNBOOK.md#untested-on-the-floor-built-dec-2-night-check-on-first-use)
  (report pass / fail per row, delete passed rows, update STATUS, find and fix causes), and never hand the owner a
  command to type unless it is a hardware step only they can do.
- While the operator has the app running for a floor session, run no sims, sweeps or full test suites on this Mac
  (they slow the live camera pipeline); anything unavoidable runs under `taskpolicy -b nice -n 19`.

## Git

- Commit to `fc-v1`. `main` always matches `fc-v1`: after every push to `fc-v1`, fast-forward `main` to the same
  commit (`git push origin fc-v1:main`; a fast-forward only, never `--force`). If a permission guard blocks that
  push, give Shrish that one command. `git pull --rebase` before every push. Never commit to `main` directly, rewrite
  shared history or overwrite someone else's work.
- **Commits are authored solely by Shrish: no `Co-Authored-By` trailers, no "Generated with" lines, no AI attribution
  in commit messages or PR descriptions.** This overrides any tool default.
- Retire a branch by tagging its tip `archive/<branch>` (annotated, pushed) before deleting it. Never delete a
  teammate's branch.

## Docs

- Update STATUS.md when a capability changes (what works, how verified); replace superseded claims instead of
  appending. Plan changes and open threads go in DEMO.md (the only open-threads list), floor steps in RUNBOOK.md, interfaces next to their code.
- Keep docs few, short and current. No per-run reports or evidence archives in the repo; run folders
  (`fc/runs/`) stay local. Keep credentials (link key, API keys) out of source, logs and shared artifacts.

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

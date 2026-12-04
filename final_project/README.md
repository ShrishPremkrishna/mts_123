# final_project: Pupper FC

The CS123 final project: two Pupper robots (blue = `mts`, red = `pupper-red`) play 1v1 soccer. One laptop process
(overhead camera → brain → signed UDP) drives each robot's stock walker through a small Pi bridge.

**Status: finished.** Demoed Dec 3, 2026 at CODA; release tag `demo-2026-12-03`. Results and limits:
[fc/STATUS.md](fc/STATUS.md).

## Start here

- [fc/HANDOFF.md](fc/HANDOFF.md): what it is, how it works, where every file lives.
- [fc/README.md](fc/README.md#quickstart): run it (sim: `fc/run.sh`, then http://127.0.0.1:8800/; then real robots).
- [fc/STATUS.md](fc/STATUS.md): what works and how it was verified.
- [fc/DEMO.md](fc/DEMO.md): the show plan as run, and the one open-threads list (future work).
- [fc/RUNBOOK.md](fc/RUNBOOK.md): floor procedure. [fc/SPEC.md](fc/SPEC.md): the module and wire contract.

## Folders

| Folder | What it is |
| --- | --- |
| [fc/](fc/HANDOFF.md) | The project: laptop app, Pi side (`fc/robot/`), tests, config, notes |
| [overhead_perception/](overhead_perception/README.md) | Ryan's camera library; `fc/eye.py` builds on its `fieldcam` package |
| [pupper_fc/](pupper_fc/README.md), [behaviors/](behaviors/README.md) | What is left of the first FC stack; `fc/` does not import them, `gemini_pupper`'s `fc_walk_kick` mode does |
| `conftest.py`, `pytest.ini` | The `--fast` test option and the list of slow tests it skips |

## Historical (pre-Nov 23)

The first FC stack (laptop lobby and replay, leg-kick executor, behaviors runbooks, Pi build and test handoff,
delivery plan, demo script) left the tree on 2026-11-24. It is kept at git tag `archive/pre-fc-v1-cleanup`
(`git show archive/pre-fc-v1-cleanup:final_project/README.md`).

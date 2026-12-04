# pupper_fc (pre-v1 remnant)

- **What this is:** what is left of the first Pupper FC attempt's gameplay library: given where the robot and ball
  are, decide a velocity command or a kick. Pure Python, no robot connection; includes a simple 2D simulator. Our
  work.
- **Status:** superseded on 2026-11-23 by [`../fc/`](../fc/README.md) (status: [fc/STATUS.md](../fc/STATUS.md)).
  Commits 2026-11-12 to 2026-11-24. The lobby, replay viewer, camera setup and laptop package were removed on
  2026-11-24; restore them with `git checkout archive/pre-fc-v1-cleanup -- final_project/pupper_fc`.
- **Who:** Shrish Premkrishna (all 17 commits).
- **Pupper FC:** not imported by `fc/`. It is kept because other old code still imports it: the `fc_walk_kick`
  session mode in `gemini_pupper/robot/` (`fc_walk_kick.py`, `fc_release_profile.py`),
  `foundation/hardware/fc_walk_kick_release.py` and `runtime_identity.py`, [`../behaviors/`](../behaviors/README.md),
  and `overhead_perception/fieldcam/gameplay.py`.
- **Run:** tests only: `.venv-api/bin/python -m pytest -q final_project/pupper_fc/tests final_project/behaviors` from
  the repo root (`.venv-api` setup: [gemini_pupper README](../../gemini_pupper/README.md#offline-checks)). This is the
  command recorded on 2026-11-24; it is not part of the Pupper FC test suite.

| Path | What it is |
| --- | --- |
| `model.py` | Shared types: field coordinates, observation, command, limits |
| `controller.py` | Approach-and-shot play for one robot: observation in, command out |
| `tactics.py` | Role selection per robot and goal guarding |
| `integration.py` | State and intent executor with replay from a JSONL file |
| `kick_handoff.py`, `operator_kick_receipts.py` | Who owns the legs during a kick; reads the kick acknowledgements of the `gemini_pupper` server |
| `paw_approach.py` | Steer to a ball position that suits one front foot |
| `obstacles.py` | Stop / hold gate from front-camera detection boxes |
| `simulation.py` | Approximate 2D soccer sandbox (not a contact model of the robot) |
| `tests/` | Tests for the files above |

# behaviors (pre-v1 remnant)

- **What this is:** what is left of the first Pupper FC attempt's robot-side code: one robot walks to the ball and
  kicks it, with guards on every velocity command (a camera gate and a deadline after which a command is dropped).
  Python, written to run on the robot's Pi under ROS 2. Our work.
- **Status:** superseded on 2026-11-23 by [`../fc/`](../fc/README.md) (status: [fc/STATUS.md](../fc/STATUS.md)).
  Commits 2026-11-16 to 2026-11-24. Kick nodes, ball detector, movement-trial tools, launch files, policies and the
  robot runbook were removed on 2026-11-24; restore them with
  `git checkout archive/pre-fc-v1-cleanup -- final_project/behaviors`.
- **Who:** Shrish Premkrishna (all 26 commits).
- **Pupper FC:** not imported by `fc/`. It is kept because other old code still loads it: the `fc_walk_kick` profile
  in `gemini_pupper/robot/fc_release_profile.py` pins these files, and `foundation/hardware/runtime_identity.py`
  verifies them. It imports [`../pupper_fc/`](../pupper_fc/README.md).
- **Run:** tests only, no robot: `.venv-api/bin/python -m pytest -q final_project/pupper_fc/tests final_project/behaviors`
  from the repo root (`.venv-api` setup: [gemini_pupper README](../../gemini_pupper/README.md#offline-checks)). This is
  the command recorded on 2026-11-24; it is not part of the Pupper FC test suite.

| Path | What it is |
| --- | --- |
| `run_through_kick.py`, `run_through_kick_node.py` | The kick: line up behind the ball, then walk through it; and its ROS 2 service |
| `combined_fc_runner.py` | Runs the field executor, the guarded walker and the leg kick as one owner |
| `fc_executor_bridge.py` | Carries the gameplay executor's commands to the robot once explicitly armed |
| `body_command_guard.py` | Camera gate on the velocity command actually sent |
| `command_deadline.py`, `command_path_evidence.py` | Wire format for commands with a deadline; shared records of the guarded path |
| `overhead_ingress.py` | Receives the overhead camera's UDP state on the Pi and republishes it as a ROS topic |
| `_fake_ros.py` | Stand-ins for the ROS libraries, so the code imports on a machine without ROS |
| `test_*.py` | Tests for the files above |

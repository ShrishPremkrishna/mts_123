# CS 123: PD Control Lab

## In this repo

- **What this is:** the first lab in this repo (its number is not stated here): a PD controller (a torque from
  position error and velocity error) for one Pupper joint. Course starter code that the team filled in (`KP`, `KD`
  and the control law are set). The rest of this README is the course's text.
- **Status:** finished lab, historical. The starter is the repo's first commit (2026-08-16, by ankushDhawan5812, at
  the repo root); commits in this folder 2026-09-28 to 2026-10-27.
- **Who:** Shrish Premkrishna (all 4 commits in this folder).
- **Pupper FC:** not used by Pupper FC (the final project, [`final_project/fc`](../final_project/fc/README.md)).
- **Run:** on the robot, with its ROS 2 stack: see [Running](#running). Without a robot:
  `foundation/tests/test_pd_runtime.py` and `foundation/tests/test_classical.py` load this folder's code.
- **Team addition:** `control_math.py` (2026-10-27), not listed under Files below.

Student code for the PD control lab. You will implement a PD controller for a single Pupper joint (`leg_front_l_3`, the last link of the front-left leg).

## Files

- `pd_control.py` — ROS 2 node that subscribes to `/joint_states` and publishes torque commands. Fill in `KP`, `KD`, `get_target_joint_info`, and `calculate_torque`.
- `pd_control.launch.py` — launches `ros2_control_node`, the joint state / IMU broadcasters, and the forward command controller.
- `pd_control.yaml` — controller configuration (which joint is commanded, update rate, broadcasters).

## Running

```bash
ros2 launch pd_control.launch.py   # in one terminal
python3 pd_control.py               # in another
```

Press Ctrl+C to stop; the node sends zero torque before shutting down.

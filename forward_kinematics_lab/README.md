# CS 123: Forward Kinematics Lab

## In this repo

- **What this is:** the week 2 lab (Lab 2): compute where each of Pupper's four feet is from its joint angles.
  Course starter code that the team filled in. The rest of this README is the course's text, plus one section the
  team added ([Record and export foot motion](#record-and-export-foot-motion)).
- **Status:** finished lab, historical. Commits 2026-09-28 to 2026-10-27.
- **Who:** Shrish Premkrishna (all 7 commits).
- **Pupper FC:** not used by Pupper FC (the final project, [`final_project/fc`](../final_project/fc/README.md)).
- **Run:** on the robot, with its ROS 2 stack: see [Running](#running). Without a robot:
  `foundation/tests/test_forward_kinematics.py` and `foundation/tests/test_recorded_motion.py` load this folder's code.
- **Team additions:** `record_motion.py` (2026-10-27) and `wave_01/` (a recorded ROS 2 bag, 2026-10-05). `.gitignore`
  is the only file not described below.

Student code for the forward kinematics lab. You will implement the forward kinematics of
all four of Pupper's legs (`leg_front_l`, `leg_front_r`, `leg_back_l`, `leg_back_r`, each with
joints `_1`, `_2`, `_3`) and visualize the end-effector (foot) positions, either in your
browser (viser) or in RViz2.

## Files

- `forward_kinematics.py` — ROS 2 node that subscribes to `/joint_states`, computes the foot
  position of every leg, and publishes them on `leg_<leg>_end_effector_position` (one topic
  per leg) plus one colored sphere per leg on `marker`.
  Fill in `rotation_y`, `rotation_z`, `translation`, then the front-left leg
  (`fk_front_left`: `T_1_2`, `T_2_3`, `T_3_ee`, `T_0_ee`, `end_effector_position`; `rotation_x`
  and `T_0_1` are given), and finally the other three legs (`fk_front_right`, `fk_back_left`,
  `fk_back_right`). The hip joint origins you need for `T_0_1` of each leg are listed in the
  comments of `forward_kinematics.py` and come from `pupper_v3.urdf.xacro`. A leg whose function still returns `None` is skipped, so you can check
  each leg as you go.
- `forward_kinematics_viser.py` — browser-based 3D viewer (robot model from `/joint_states`
  and the spheres from `marker`). Started automatically by the launch file.
- `forward_kinematics.launch.py` — launches `ros2_control_node`, the robot state publisher,
  the joint state / IMU broadcasters, the kp/kd forward command controllers, the Foxglove
  bridge, and the viser viewer.
- `forward_kinematics.yaml` — controller configuration (update rate, joints, broadcasters).
- `forward_kinematics.rviz` — RViz2 config with the robot model and the end-effector markers
  already added, if you would rather use RViz2 over a forwarded X session.
- `forward_kinematics_layout.json` — Foxglove layout, if you prefer Foxglove.

The node holds the legs limp by continuously commanding zero kp and kd, so you can move the
legs by hand and watch the markers follow the feet. The numeric positions are shown in the
viewer's side panel (or `ros2 topic echo /leg_front_l_end_effector_position`).

Marker colors: front-left **green**, front-right **red**, back-left **blue**, back-right
**yellow**.

## Running

```bash
ros2 launch forward_kinematics.launch.py   # in one terminal
python3 forward_kinematics.py              # in another
```

### Viewing in the browser (viser)

The launch file starts the viewer, and both it and `forward_kinematics.py` print the link to
open when they start. On the same network as the Pupper, open

```
http://<pupper-ip>:8080
```

in a browser (several people can have it open at once). If you can only reach the robot over
SSH, forward the port from your laptop and browse to `http://localhost:8080` there:

```bash
ssh -N -L 8080:localhost:8080 pi@<pupper-ip>
```

Use `viser:=false` to skip the viewer or `viser_port:=8081` to change the port.

### Viewing in RViz2

RViz2 still works exactly as before (all four markers are on the same `marker` topic):

```bash
rviz2 -d forward_kinematics.rviz           # in a third terminal
```

## Record and export foot motion

`record_motion.py` subscribes to existing joint and four foot topics. The recorder
does not launch ROS controllers or publish motor commands. Start the course FK
publisher in its supervised setup first, then record to a new file:

```bash
python3 record_motion.py record --out motion.jsonl --seconds 30
python3 record_motion.py export motion.jsonl --out front-right-motion.json --leg front_r
```

Existing MCAP bags can be decoded offline, without ROS or bag playback. This
optional importer needs `python3 -m pip install mcap-ros2-support==0.6.0`:

```bash
python3 record_motion.py import-mcap wave_01/wave_01_0.mcap --out wave_01.jsonl
python3 record_motion.py export wave_01.jsonl --out front-right-motion.json --leg front_r --start 0.92
```

The explicit `--start`/`--end` window uses seconds since the recording's first
sample and records exclusions in the export. The example skips the saved bag's
initial period without joint feedback. Export never silently drops invalid
samples inside that window. It matches named joints to each foot's FK within
50 ms and 2 mm, rejects clock disagreement or large sample gaps, and validates
joint bounds, interpolated reachability and joint speed before writing. Foot
messages lack acquisition timestamps, so this is approximate receipt alignment.

The output is for [Lab 3 replay](../ik_heuristic_walking_lab/README.md#replay-recorded-foot-motion).
Only front-right replay is wired to that lab's controller. Other legs can be
exported for offline analysis if valid; changing the `leg` label cannot make a
recording suitable for a different motor interface.

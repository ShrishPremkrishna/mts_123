# Pupper policy deploy

## In this repo

- **What this is:** the code that runs a trained walking or trick policy (a neural network) on the robot, and the
  scripts that install it there. A copy of the course's repository
  [cs123-stanford/pupper_gait_deploy](https://github.com/cs123-stanford/pupper_gait_deploy), added 2026-10-27 and
  then changed by the team: command timeouts, a slew limit on joint targets, stop handling, more host tests (26
  files changed). The rest of this README is the course's text, plus the team's paragraphs on command expiry under
  [How the controller reads a policy](#how-the-controller-reads-a-policy).
- **Status:** historical; used for Lab 4 and Lab 6 and by the earlier, superseded FC stack. Commits 2026-10-27 to
  2026-11-19.
- **Who:** course staff wrote the original; Shrish Premkrishna made all 19 commits here.
- **Pupper FC:** no code in the final project ([`final_project/fc`](../final_project/fc/README.md)) refers to this
  folder.
- **Run:** on a laptop, no robot: `bash pupper_gait_deploy/test/run_host_test.sh` from the repo root (it needs the
  sibling `pupperv3-monorepo/` for one header). On the robot: `./deploy.sh`, below.

| Path | What it is |
| --- | --- |
| `src/` | The controller (`neural_controller.cpp`, C++, a ROS 2 package) and its helper headers |
| `policies/` | Three shipped policy files (two are about 39 MB each) |
| `deploy.sh`, `install.py`, `download_policy.py` | Download a policy, copy this code into the robot's `pupperv3-monorepo`, rebuild, launch |
| `launch.py`, `config.yaml`, `robot_trims.example.yaml` | ROS 2 launch file, controller settings, example of per-robot motor gain trims |
| `test/` | Host tests (C++) and their reference data; `run_host_test.sh` builds and runs them |
| `docs/` | The gamepad diagram shown below |

Deploys neural-network policies trained in [pupper-mjlab](https://github.com/cs123-stanford/pupper-mjlab)
onto Pupper v3. This repo holds the on-robot controller code, the launch/config
files, and the shipped policies; `install.py` copies them into
`pupperv3-monorepo` and rebuilds, and `deploy.sh` does the whole thing
including launch.

## Deploying your policy

Pupper training runs upload their deploy JSON to the W&B run's **Files**, under
the stable name `policy.json`, when the run ends — both on a normal finish and
when you stop it with Ctrl+C. There is no export step to run by hand: pointing
the robot at your run id is the whole workflow.

```bash
# on the robot
git clone https://github.com/cs123-stanford/pupper_gait_deploy.git ~/pupper_gait_deploy && cd ~/pupper_gait_deploy
./deploy.sh --no-launch        # first time: upgrades wandb if needed (see below)
python3 -m wandb login --relogin   # once, with the same account you train with
./deploy.sh mjlab/<run-id>     # download your policy, install, rebuild, launch
# then press SQUARE on the joystick to activate your policy
```

W&B now issues ~86-character API keys, and wandb older than 0.22.3 rejects any
key that isn't 40 characters — which is what older Pupper images ship. Every
`deploy.sh` run checks the installed version and upgrades it (`pip install
--user`) when it is too old. Log in with `python3 -m wandb login` rather than
the bare `wandb` command, which may still resolve to the old copy on `PATH`.

The run id is the last path component of the W&B run URL. `download_policy.py`
accepts `entity/project/run-id`, `project/run-id`, or a bare `run-id` with
`--project`, and writes `policies/test_policy.json` in this repo — the file the
square button's controller loads.

```bash
./deploy.sh mjlab/abc123xy                   # download + install + rebuild + launch
python3 download_policy.py mjlab/abc123xy    # download and validate only
python3 download_policy.py --validate-only policies/test_policy.json
```

Validation is not cosmetic: a frame-size or joint-order mismatch between the
policy and the controller is silent on the robot until the legs move. The
validator checks the declared observation layout against the controller's
provider menu, the network shapes, the joint order, and any reference tables,
and prints what the controller will do with the file.

## Joystick map

![CS 123 gamepad gait diagram](docs/gamepad_gait_diagram.png)

After boot every controller spawns inactive; press a button to bring one in.
E-stop is the right-stick press; the options button releases it and
re-activates the last controller.

| Button | Controller | Policy |
| --- | --- | --- |
| X (cross) | `neural_controller_default` | the default policy shipped in this repo |
| circle | `neural_controller_three_legged` | three-legged gait |
| triangle | `neural_controller` | the original walking policy |
| square | `neural_controller_student` | **your deployed policy** |

The square controller only spawns once a `test_policy.json` has been
installed, so a fresh robot boots clean before your first deploy.

## How the controller reads a policy

For gait-reference policies with a velocity-command observation, `/cmd_vel`
expires **0.25 seconds after receipt** by default. Set `cmd_vel_timeout_s` before
loading the controller to choose a value from 0.05 to 1.0 seconds; it is read-only
after load. Missing, expired or nonfinite x/y/yaw commands become zero requested
velocity. Expiry uses a steady clock and forces the next policy inference even
on a cycle that would normally repeat the previous action. Initialization and
skill/reference playback keep their existing behavior.

The read-only parameters `cmd_vel_expiry_supported` and
`cmd_vel_expiry_timeout_s` report the loaded behavior. Support is derived from
the policy's gait-reference and command inputs, not its controller name. Legacy
policies without gait references, motion-tracking skills, and target-conditioned
learned kicks are **unsupported** by this timeout; zero can mean a ball target
for a learned kick, so it is not used as cancellation there. Activation clears
the previous command and rejects callbacks from older activations.

This bounds receipt age at a running controller, not physical stopping time.
It cannot detect an old command repeatedly republished upstream, establish the
publisher's sample age, or stop a stalled controller or motor board. Normal Stop
and emergency-stop procedures remain separate.

Opt-in `cmd_vel_contract: fc_deadline_v1` instead accepts bounded String envelopes
on `/fc/body_command/admitted`. The original issue/deadline, source instance and
sequence survive the camera guard; a relay may veto but cannot extend them.
The controller checks the original Linux monotonic deadline on every update,
including held-inference cycles. A fresh source zero after activation binds one
bridge instance. A veto cannot be undone by replaying its earlier allowed copy;
genuine zeros and vetoes bypass clipping and heading hold. This mode requires
the same Linux boot/time namespace, a gait velocity policy, `game_buttons: false`,
`reference_tricks: false` and an empty `chord_partner`. It does not subscribe to
legacy Twist, pose, joystick or reference-trick inputs. Emergency Stop remains.

Read-only loaded-contract parameters and callback-driven
`~/command_authority` status distinguish capability from current source binding.
The bridge waits for fresh matching binding before arm, so restarting it against
an old native binding requires deliberate native Stop/Start. The
[FC integration](../final_project/behaviors/README.md) selects this as a separate
candidate; it requires a target-compatible controller rebuild and physical
acceptance. The software deadline is not a hardware watchdog or braking bound.

The policy JSON is self-describing: the controller reads the network weights,
kp/kd gains, action scale, default pose, joint limits, observation history,
and the observation frame layout (an ordered list of named components —
`obs_spec`) out of the file. It also applies:

- **`command_clip`** — the trained command ranges; the teleop command is
  clamped to them before the policy sees it, exactly as in training.
- **`heading_hold`** — an IMU-yaw P-loop: while walking with a quiet commanded
  yaw, the yaw command becomes a clipped correction toward the heading
  captured when yaw went quiet. Trained runs stamp their own parameters;
  `"kp": 0` disables.
- **`gait_reference`** — for policies that track a phase-clocked reference
  gait, the controller reproduces the reference from tables in the JSON and
  feeds the policy the same 12-dim offset it saw in training.
- **`trick` + `motion`** — trick policies from pupper-mjlab's tracking task
  (`export_trick.py`) carry their reference motion: the controller plays it
  on the wall clock once the policy has faded in (frame 0 before, the last
  frame after), aligned to the robot's heading at activation, and feeds the
  policy the reference joints and body orientation it tracked in training
  (`motion_command`, `motion_anchor_ori_b`, plus `joint_vel_rel`).
- **`trick.clips`** — optional clip table (pupper-mjlab's `concat_clips`).
  The controller plays the first clip, follows each clip's `next`, repeats a
  looping clip, and holds the last frame of a clip with nowhere to go. A clip
  name published on `~/clip` (`std_msgs/String`) plays at the next clip
  boundary; `~/clip_status` reports what is playing. Policies without clips
  play once through, as before.

Two per-controller parameters are off by default, so every controller in
`config.yaml` behaves exactly as before; other launch files (for example the
Gemini Pupper lab's) turn them on for their own controllers:

- **`speed_cap`** — for slot policies, replaces the walk/run speed cap so the
  policy can run without holding a button (0 = keep the policy's caps).
- **`reference_tricks`** — for slot policies, accepts a joint-offset reference
  on `~/reference_trick` (`Float32MultiArray`: `playback_s`, `active_s`,
  `cross_fade_s`, then an n x 12 table) and plays it once through the slot
  overlay. Only references the policy was trained on make sense.

Policies from the original lab pipeline (plain 36-dim frame, no `obs_spec`)
keep loading unchanged — that is what the triangle and circle slots run.

## Repo layout

- `src/neural_controller.{cpp,hpp}` — the ros2_control controller.
- `src/obs_spec.hpp` — resolves the JSON's declared observation layout against
  the controller's provider menu.
- `src/command_filter.hpp` — command clip + heading hold.
- `src/gait_reference*.hpp` — reference-table lookup and JSON parsing.
- `src/trick_motion.hpp` — trick policies' reference motion and the
  relative-orientation observation.
- `config.yaml` / `launch.py` — controller instances, button map, teleop.
- `install.py` — copies everything into the monorepo and rebuilds.
- `download_policy.py` — fetch + validate a policy from a W&B run.
- `policies/` — the shipped policies: `default_policy.json` (X),
  `legacy_walk_policy.json` (triangle), `three_legged_policy.json` (circle);
  your deploy lands here as `test_policy.json`.

## Tests

`test/gait_golden.json` holds reference offsets generated from the trained
mjlab env itself, covering standing, trot, fast forward/backward,
lift-in-place turning, and the time-reversed cases. The C++ has to reproduce
them; `test_command_filter.cpp` covers the command clip, heading hold, and
observation-layout resolution; `test_trick_motion.cpp`
checks the trick observation math against goldens from mjlab's own functions.

```bash
./test/run_host_test.sh      # laptop, no ROS or gtest needed
colcon test --packages-select neural_controller   # on the robot, in the build
```

This is the check that matters most. The failure it guards against — a
truncating `%` instead of a floor-modulo when the phase goes negative, which
is what a backward or turn-in-place command produces — is invisible in a code
review and produces a policy being fed an input it has never seen.

## Notes and gotchas

- **Phase clock.** The controller runs at 520 Hz / `repeat_action` 10 = 52 Hz,
  while the policy trained at 50 Hz. Reference phase is driven off wall-clock
  seconds since the policy took over, not a step count, and kept in `double`:
  a `float` visibly quantizes the phase after a few minutes of uptime.
- **Teleop range.** `scale_linear.x` is 1.5 m/s at full stick. The effective
  cap is min(teleop scale, the policy's `command_clip`), so set the cap at
  export time — the config scale only needs to be at least the widest policy
  you intend to deploy.
- **First run.** `max_body_angle` is 1.5 rad for the student slot (vs 0.52
  for the walking modes) so an early attempt does not trip the fall e-stop
  immediately. Tighten it once your gait is trusted.
- **Per-robot trims.** `kp_scale` in `config.yaml` is 1.0 everywhere. If one
  of your robot's motors is weaker or stiffer than the rest, copy
  `robot_trims.example.yaml` to `robot_trims.yaml` (gitignored) and set the
  scales there; `install.py` writes them into the installed config. The scale
  is relative to the policy's kp — retune if your checkpoint's kp differs.
- **Inference cost.** Watch `~/policy_inference_latency_seconds`; there is
  ~19 ms of budget per policy step.

# CS123 Pupper

The shared repository of a Stanford CS123 team (fall 2026): [ShrishPremkrishna/mts_123](https://github.com/ShrishPremkrishna/mts_123).
It holds the course labs and the final project, **Pupper FC**: two Pupper quadruped robots play 1v1 soccer, driven
by one laptop process that watches the field through an overhead camera.

**Status: finished.** Pupper FC was demoed live on Dec 3, 2026 at CODA (Stanford). The release that ran is git tag
`demo-2026-12-03`; later commits are docs, comments and cleanup. Work is on branch `fc-v1`; `main` is always the
same commit.

**Start here:** [final_project/fc/HANDOFF.md](final_project/fc/HANDOFF.md) (what the project is, how it works,
where every file lives). Working rules for people and agents: [AGENTS.md](AGENTS.md).

## Run Pupper FC in simulation (any Mac, no robot)

Needs Git and Python 3.12 (`brew install python@3.12`, or point `FC_PYTHON` at any 3.12 interpreter).

```sh
GIT_LFS_SKIP_SMUDGE=1 git clone --branch fc-v1 https://github.com/ShrishPremkrishna/mts_123.git && cd mts_123/final_project
fc/run.sh          # first run creates ../.venv-fc from fc/requirements.txt; then open http://127.0.0.1:8800/
../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests                       # pre-push set, ~1.5 min
../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests   # everything, ~5 min
```

## Pupper FC docs

| Doc | What it is |
| --- | --- |
| [fc/HANDOFF.md](final_project/fc/HANDOFF.md) | Start page: the system, the principles, a map of every file |
| [fc/STATUS.md](final_project/fc/STATUS.md) | What works and how it was verified (robot / device-free / sim); the demo-day record |
| [fc/DEMO.md](final_project/fc/DEMO.md) | The show plan as run, and the one open-threads list (future work) |
| [fc/RUNBOOK.md](final_project/fc/RUNBOOK.md) | Floor procedure for running the robots (stops first) |
| [fc/README.md](final_project/fc/README.md) | App usage: screens, commands, real-robot setup |
| [fc/SPEC.md](final_project/fc/SPEC.md) | Module and wire contract |
| [fc/robot/README.md](final_project/fc/robot/README.md) | Pi side: bridge, `fcctl.sh`, stops, IMU driver |

## What is in this repo

| Folder | What it is | Status |
| --- | --- | --- |
| [final_project/fc](final_project/fc/HANDOFF.md) | Pupper FC, the final project | Finished, demoed Dec 3, 2026, tag `demo-2026-12-03` |
| [final_project/overhead_perception](final_project/overhead_perception/README.md) | Camera library: overhead phone → tags, robots, ball → field positions | In use: `fc/eye.py` loads its `fieldcam` package |
| [final_project/pupper_fc](final_project/pupper_fc/README.md), [final_project/behaviors](final_project/behaviors/README.md) | Remnants of the first FC attempt | Replaced by `fc/` on Nov 23; `fc/` does not import them; kept because `gemini_pupper` still does. The rest of that stack is at tag `archive/pre-fc-v1-cleanup` |
| [foundation](foundation/README.md) | Team support: offline check scripts, robot packaging tools, dated result reports, the session checkpoint | Mostly historical |
| [pd_control_lab](pd_control_lab/README.md) | First lab: PD controller for one leg joint | Finished lab |
| [forward_kinematics_lab](forward_kinematics_lab/README.md) | Lab 2: foot positions from joint angles | Finished lab |
| [ik_heuristic_walking_lab](ik_heuristic_walking_lab/README.md) | Lab 3: inverse kinematics, a hand-designed trot | Finished lab |
| [lab4_step4](lab4_step4/README.md) | Record of one Lab 4 walking-policy training run | Finished |
| [follow_me_pupper](follow_me_pupper/README.md) | Lab 5: follow a person with the onboard camera | Finished lab |
| [gemini_pupper](gemini_pupper/README.md) | Lab 6: voice and camera control through Gemini | Finished lab; the source of FC's leg-kick policy file |
| [implicit_compliance](implicit_compliance/README.md) | Optional lab: contact and surface classification from joint readings | Finished experiment |
| [pupper-mjlab](pupper-mjlab/README.md) | Simulation training framework (course fork of mjlab) with the team's run records | Vendored with team commits |
| [pupper_gait_deploy](pupper_gait_deploy/README.md) | On-robot controller that runs trained policies (course repo) | Vendored with team commits; not used by FC |
| [pupperv3-monorepo](pupperv3-monorepo/README.md) | The Pupper v3 robot platform | Vendored reference copy; FC runs on the copy installed on each Pi |
| [pupper_rebase](pupper_rebase/README.md) | Scripts that bring a class Pupper image up to the course build | Vendored |
| [pupper-gait-tuner](pupper-gait-tuner/README.md) | Browser tool for live gait tuning | Vendored |
| [UniMate](UniMate/README.md) | Text-to-motion research code | Vendored; not used by FC |
| [ros2_cheats_sheet](ros2_cheats_sheet/README.md) | ROS 2 cheat sheets | Vendored reference |

The vendored folders are plain directories, not submodules. Not in git, local only: virtual environments,
`final_project/fc/runs/` (run folders), and on the owner's machine `telekinetic-car/` and `pupper_mjlab_dev/`.

## Checks by area

Run from the repository root after the setup linked in each row. Passing tests does not establish physical performance.

| Work | Offline check |
| --- | --- |
| Pupper FC | `cd final_project && ../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests` (`fc/run.sh` creates `.venv-fc`) |
| API / tool behaviour | `.venv-api/bin/python gemini_pupper/lab/test.py todo3` and `.venv-api/bin/python -m pytest -q gemini_pupper/tests/test_ordered_follow.py` ([setup](gemini_pupper/README.md#offline-checks)) |
| Browser | `npm --prefix gemini_pupper/web test` |
| CPU motion / model contracts | `FORCE_CPU=1 .venv/bin/python -m pytest -q pupper-mjlab/tests/test_pupper_foundation.py` ([setup](foundation/README.md)) |
| Native controller math | `bash pupper_gait_deploy/test/run_host_test.sh` (no ROS, no robot) |
| Linux ROS tests | [Offline ROS runner](foundation/README.md#local-numerical-setup) (Docker, test-only image) |

Only the Pupper FC row was run on demo day (the `--fast` set: [STATUS](final_project/fc/STATUS.md#demo-day-dec-3-2026-coda)).

**Other components from a fresh clone:** the clone above leaves the vendored platform's large LFS assets as pointers
(Pupper FC does not need them). Fetch what a component needs with `git lfs pull --include <path>`. For the labs the
Pi also uses its provisioned native runtime, the [pinned Hailo model](follow_me_pupper/scripts/download_model.sh) and
a built browser bundle.

## Branches and tags

- `fc-v1` and `main` are identical and are the only branches.
- Every retired branch is kept as an annotated tag `archive/<branch>` (`git tag -l 'archive/*'`, 32 tags; teammates' course-lab
  branches included: `archive/tej/opt-lab-3`, `archive/tej/opt-lab1-implicit-compliance`, `archive/markus/opt-lab-2`). Restore
  one with `git branch <name> archive/<name>`.
- `demo-2026-12-03` is the release that ran at the demo.

## Real robots and credentials

Robot setup, the link key (`fc/config/link.key`, git-ignored) and per-site `robots.json` are in
[fc/README.md](final_project/fc/README.md#quickstart). ssh aliases (`mts`, `pupper-red`) are each operator's own
`~/.ssh/config`. Wi-Fi passwords are typed into the robots and are not in the repo. Keep credentials out of the
repo, logs and shared artifacts.

`python3 foundation/scripts/session_status.py` prints the dated checkpoint (owners, access, pointers into the docs
above); it never contacts a robot.

## Owner's machine (Shrish only)

- Checkout `/Users/shrish/workspace/cs123`. No other worktrees remain (Dec 3). The legacy worktree and the
  artifacts folder named in older foundation docs are not on this machine.
- `ssh mts` / `ssh pupper-red` via Shrish's ssh config and Tailscale.
- Gemini key (Lab 6) at `~/.config/gemini-pupper/api_key`: never print it; ask before API spend above $5.
- Course notes: Obsidian vault `Fall2026Classes/Cs123` (start at `CS123.md`); public site
  [cs123-stanford.readthedocs.io](https://cs123-stanford.readthedocs.io/en/latest/).

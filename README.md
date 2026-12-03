# CS123 Pupper

The team's shared repository, [ShrishPremkrishna/mts_123](https://github.com/ShrishPremkrishna/mts_123). Work lands on
`fc-v1`; `main` is fast-forwarded to the same commit after every push, so the two always match.

The final project is **Pupper FC**: two autonomous soccer-playing Puppers, tracked by an overhead camera, demo Dec 3,
2026. Its code is [final_project/fc](final_project/fc/README.md).

## Start here: run Pupper FC in simulation (any Mac, no robot)

Needs Git and Python 3.12 (`brew install python@3.12`, or point `FC_PYTHON` at any 3.12 interpreter).

```sh
GIT_LFS_SKIP_SMUDGE=1 git clone --branch fc-v1 https://github.com/ShrishPremkrishna/mts_123.git && cd mts_123/final_project
fc/run.sh          # first run creates ../.venv-fc from fc/requirements.txt; then open http://127.0.0.1:8800/
../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests   # full suite, ~4 min
```

Then read, in this order:

| Doc | What it is |
| --- | --- |
| [fc/STATUS.md](final_project/fc/STATUS.md) | What works and how it was verified (robot / device-free / sim) |
| [fc/DEMO.md](final_project/fc/DEMO.md) | The Dec 3 plan and the one open-threads list |
| [fc/RUNBOOK.md](final_project/fc/RUNBOOK.md) | Floor session procedure (stops first) |
| [fc/README.md](final_project/fc/README.md) | App usage: screens, commands, real-robot setup |
| [fc/SPEC.md](final_project/fc/SPEC.md) | Module and wire contract |
| [fc/robot/README.md](final_project/fc/robot/README.md) | Pi side: bridge, `fcctl.sh`, stops, IMU driver |
| [AGENTS.md](AGENTS.md) | How agents (and people) work in this repo |

`python3 foundation/scripts/session_status.py` prints the dated session checkpoint (robot access, owners, pointers to fc/HANDOFF.md and fc/DEMO.md;
it never contacts a robot).

## Code map

| Component | Location and role |
| --- | --- |
| **Pupper FC (current)** | [final_project/fc](final_project/fc/README.md): one laptop process (overhead camera → brain → signed UDP at 30 Hz) drives each robot's stock walker through a small Pi bridge ([fc/robot](final_project/fc/robot/README.md)). |
| Overhead camera pipeline | [final_project/overhead_perception](final_project/overhead_perception/README.md), used by `fc/eye.py`. |
| Earlier FC stacks | Removed from the tree on 2026-11-24; preserved at tag `archive/pre-fc-v1-cleanup` (superseded branches at other `archive/*` tags). The [pupper_fc](final_project/pupper_fc/README.md) / [behaviors](final_project/behaviors/README.md) remnant is still imported by `gemini_pupper`'s `fc_walk_kick` mode. |
| Voice and tool harness (Lab 6) | [gemini_pupper](gemini_pupper/README.md) |
| Person following (Lab 5) | [follow_me_pupper](follow_me_pupper/README.md) |
| Gait and trick training | [pupper-mjlab](pupper-mjlab/README.md) |
| Native policy deployment | [pupper_gait_deploy](pupper_gait_deploy/README.md) |
| Early labs | [PD control](pd_control_lab/README.md), [forward kinematics](forward_kinematics_lab/README.md), [IK walking](ik_heuristic_walking_lab/README.md), [implicit compliance](implicit_compliance/README.md) |
| Platform and tools | [pupperv3-monorepo](pupperv3-monorepo/README.md), [pupper_rebase](pupper_rebase/README.md), [UniMate](UniMate/README.md), [pupper-gait-tuner](pupper-gait-tuner/README.md) (vendored directories, not submodules) |
| Evidence and lab submission | [foundation](foundation/README.md), incl. [the Lab 6 packet](foundation/submission/lab6/README.md) and the old stack's [hardware procedure](foundation/HARDWARE_CHECKLIST.md) |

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

**Other components from a fresh clone:** the clone above leaves the vendored platform's large LFS assets as pointers
(Pupper FC does not need them). Fetch what a component needs with `git lfs pull --include <path>`. The Pi also uses its
provisioned native runtime, the [pinned Hailo model](follow_me_pupper/scripts/download_model.sh) and a built browser
bundle.

## Real robots and credentials

Robot setup, the HMAC link key (`fc/config/link.key`, gitignored) and per-site `robots.json` are in
[fc/README.md](final_project/fc/README.md#quickstart). ssh aliases (`mts`, `pupper-red`) are each operator's own
`~/.ssh/config`. Keep credentials out of the repo, logs and shared artifacts.

## Owner's machine (Shrish only; not needed by anyone else)

Dated local notes; other clones ignore this section.

- Checkout `/Users/shrish/workspace/cs123`; legacy worktree `/Users/shrish/workspace/cs123-foundation` (branch
  `pupper-foundation`, older engineering work and local evidence). Ignored `artifacts/` links into it; more archives in
  `/Users/shrish/workspace/pupper-foundation-artifacts`.
- Gemini key at `~/.config/gemini-pupper/api_key` (verify access without printing it; ask before API spend above $5).
- `ssh mts` / `ssh pupper-red` via Shrish's ssh config and Tailscale.
- Course notes: Obsidian vault `Fall2026Classes/Cs123` (start at `CS123.md`); public site
  [cs123-stanford.readthedocs.io](https://cs123-stanford.readthedocs.io/en/latest/).

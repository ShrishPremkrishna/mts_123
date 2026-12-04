# Gemini Pupper

## In this repo

- **What this is:** the week 6 lab (Lab 6): talk to Pupper. A browser app sends voice and camera to Google's Gemini
  model; when the model wants the robot to move, the app calls a small server on the robot. Course starter code (Peng
  Xu's, credited below) that the team filled in and extended a lot.
- **Status:** finished lab, historical. Commits 2026-10-27 to 2026-11-20. The Lab 6 write-up material is in
  [`foundation/submission/lab6`](../foundation/submission/lab6/README.md).
- **Who:** Shrish Premkrishna (all 93 commits). The `leg_kick` clips are Tej's
  ([below](#operator-soccer-kick-candidate)).
- **Pupper FC:** the final project ([`final_project/fc`](../final_project/fc/README.md)) does not import this
  folder. One file is shared: `final_project/fc/robot/policies/leg_kick.json` is a byte copy of
  `tricks/operator/leg_kick/policy.json`, and an fc test compares the two. `robot/fc_walk_kick.py` and
  `robot/fc_release_profile.py` belong to the earlier, superseded FC stack (they import
  [`final_project/pupper_fc`](../final_project/pupper_fc/README.md) and
  [`final_project/behaviors`](../final_project/behaviors/README.md)).
- **Run:** no robot and no API key needed for [Offline checks](#offline-checks). On the robot:
  [Robot operation](#robot-operation).

| Path | What it is |
| --- | --- |
| `lab/` | The robot tools the model may call (`part2_walk.py` … `part8_secrets.py`), the model's instructions (`prompt.md`), the course checks (`test.py`) |
| `robot/` | Server on the robot: tool registry, HTTP API, job queue, ROS bridge, start / stop scripts, `launch/` |
| `web/` | Browser app (TypeScript, Vite) and its tests (`npm --prefix gemini_pupper/web test`) |
| `tricks/` | One folder per trick: `trick.yaml` plus a trained policy (`policy.json`) or a reference motion |
| `tests/` | Python tests of the server, run with a fake robot |
| `docs/` | [Architecture](docs/architecture.md), [technical reference](docs/foundation.md), the original write-up |
| `notebooks/` | `Meet_the_Loop.ipynb`, the course's Lab 6 Part 0 notebook (chat with a fake robot) |
| `conversation_guard.json`, `requirements-dev.txt` | Word patterns used to screen the model's spoken replies; pinned Python packages for the offline checks |

Pupper is the Stanford CS 123 robot dog. Gemini Live hears and sees through the browser app and moves the robot only through server-validated Python tools.

Gemini Pupper was created by [Peng Xu](https://scholar.google.com/citations?user=460NWeQAAAAJ&hl=en) (Google DeepMind). See the original repository [sippeyxp/gemini-pupper](https://github.com/sippeyxp/gemini-pupper) and the write-up [Interactive Robot Dog with Gemini Live](docs/interactive-robot-dog.md).

## Code map

Tools are `@tool` functions in `lab/part*.py`, imported by `robot/tool_registry.py` through `LAB_MODULES` and served at `GET /tools` and `POST /tools/<name>`. See [System architecture](docs/architecture.md).

## Course TODOs

TODO 1–11 are [Lab 6](https://cs123-stanford.readthedocs.io/en/latest/schedule/labs/fall-26/lab-6.html) lesson references already implemented on `main`. TODO 1, 6 and 11 are in `lab/prompt.md`. The rest are in `lab/part2_walk.py` through `lab/part5_interactive_action.py`, plus `tricks/sit_stay_shake/trick.yaml`. Student attribution and robot observations stay as recorded. The sibling [pupper-mjlab](../pupper-mjlab/) package trains Sit_Stay_Shake and Spider, and final project work goes in `../final_project/`.

## Offline checks

On a fresh Mac checkout, run these once from the monorepo root with Python 3.12 and Node 22.12+ (or a newer supported release). The Python pins reproduce the tested laptop API environment. The web dependencies come from the npm lockfile.

```bash
python3.12 -m venv .venv-api
.venv-api/bin/python -m pip install -r gemini_pupper/requirements-dev.txt
npm --prefix gemini_pupper/web ci
```

For an existing checkout, inspect `.venv-api` first. If it is a symlink, recreate the environment in a fresh checkout or move the link aside before installing. This keeps the old environment available to its owner.

Run these checks from the same directory. They use a fake robot and require no Gemini key.

```bash
.venv-api/bin/python gemini_pupper/lab/test.py todo3
.venv-api/bin/python -m pytest -q gemini_pupper/tests/test_ordered_follow.py
npm --prefix gemini_pupper/web test
```

`lab/chat.py` pairs a fake robot with the real Gemini provider. Run it only with authorization and an external API key kept out of logs.

## Robot operation

Follow [the hardware checklist](../foundation/HARDWARE_CHECKLIST.md) as the canonical procedure and read the [current session record](../foundation/results/interruption-recovery.json) before using the robot. Staging copies a release, and explicit activation makes it the runtime. Never assume source, staged and loaded versions match.

Prepare, status and app-only steps do not home the robot. `start-native` may home, so put the robot on the stand first. An operator stays present with R3 and power within reach. Check changed motions in physics replay and the viewer. Newly trained policies require course TA approval before their first hardware use. Keep limits and gains, and stop on hot motors or a fault.

Stop interrupts queued and in-flight work and requests zero velocity. Terminal job and controller state come from the robot, and the operator confirms observed motion. R3 latches a stop. Motor release and full driver shutdown are separate supervised steps.

### Operator soccer kick candidate

The optional `leg_kick` session skill contains Tej's left and right front-foot clips from `07ed0fd`. The original manifest lists a local export with no linked training run, hardware validation or recorded TA approval. The reported earlier ball contacts used a different sequence. The normal catalog skips the candidate. An offline persistent-profile rehearsal explicitly selects `PUPPER_SESSION_SKILLS=leg_kick` in both the launcher and server. Its controller uses the existing 0.5-second initialization and 1.0-second fade. The faster settings in the donor descriptor remain experimental. [Original manifest](tricks/operator/leg_kick/artifact_manifest.json)

The operator interface is `POST /operator/kick_in_place` with a JSON body such as `{"side":"left"}` and the current `X-Pupper-Command-Epoch` from `GET /health`. The caller positions the robot and ball, and the walker must already own the legs. HTTP acceptance returns a job ID. The terminal job confirms a frame at least 2.6 seconds into the requested clip and checks that the walker is again the sole active leg controller. A failed or interrupted job reports the available playback and handoff evidence. Ball contact and shot direction require independent observation. The model tool catalog and ordinary trick commands exclude this policy. The terminal `/queue/status` entry now includes machine-readable `operator_kick` evidence for the requested side, confirmed clip and restored controller when those checks ran. The [field receipt adapter](../final_project/pupper_fc/operator_kick_receipts.py) binds this to the submitting server instance and job ID. Earlier releases without this evidence remain unconfirmed for field automation.

Run `.venv-api/bin/python -m pytest -q gemini_pupper/tests/test_operator_kick.py` from the repository root for the fake-controller rehearsal.

For technical background, see the [foundation reference](docs/foundation.md). The [archived package instructions](https://github.com/ShrishPremkrishna/mts_123/blob/6a6edb0bab0c4d36e14a32c7757f98c3966c10cb/gemini_pupper/README.md) and [original course agent notes](https://github.com/ShrishPremkrishna/mts_123/blob/6a6edb0bab0c4d36e14a32c7757f98c3966c10cb/gemini_pupper/AGENTS.md) preserve the stand-alone setup, exercise map, and motion design thresholds.

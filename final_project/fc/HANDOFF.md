# Pupper FC: start here

**What it is.** Two Stanford Pupper quadrupeds play 1v1 soccer on a small fenced field, with nobody driving. One
laptop process watches the field through an overhead phone camera, decides what each robot does, and sends each
robot speed commands 30 times a second.

**Status: finished.** Demoed live on Thu Dec 3, 2026 at CODA (Stanford), the CS123 final. The release that ran is
git tag `demo-2026-12-03`; every later commit is docs, comments and cleanup. What happened that evening, from the
logs: [STATUS.md "Demo day"](STATUS.md#demo-day-dec-3-2026-coda). Owner and operator: Shrish.

No robot is needed to try it: the same code runs against a built-in simulator ([Run it](#run-it-no-robot-needed)).

## The system

```
overhead phone camera ─> eye.py ─> World (robots + ball, field frame)
                                     │
                    sim.py ──────────┤            app.py: one loop at 30 Hz, serves the operator screen
                                     ▼
                         brain.py: Coach picks who attacks and who defends,
                         each Brain turns the World into a Cmd (vx, vy, wz)
                                     │
                         link.py: signed UDP packet per robot, port 9870
                                     ▼
              on each robot's Pi:  robot/drive_bridge.py ─> velocity mux ─> the course's stock RL walker
```

- **Why this shape.** The robots carry no soccer code. Each runs the course's stock walking policy, which already
  turns "go this fast, turn this fast" into leg motion. So the project is a remote brain plus a small, strict bridge.
- **Eye** ([eye.py](eye.py)): AprilTags on four corner posts give the field; a tag on each robot's back gives its
  pose (blue = tag 10, host `mts`; red = tag 11, host `pupper-red`); the ball is found by colour.
- **Brain** ([brain.py](brain.py)): pure logic, the same object in sim and on the robots. Attack = get behind the
  ball and dribble it into the goal (the robot "shoots" by running through the ball). Defend = shadow goal-side or
  keep goal. Every command passes the safety layer: fences, the other robot, speed and acceleration limits.
- **Link and bridge** ([link.py](link.py), [robot/drive_bridge.py](robot/drive_bridge.py)): each packet is signed
  with a shared key and expires after 0.25 s, so a dead laptop or Wi-Fi stops the robot by itself. The bridge also
  holds zero on a bad IMU and drops the legs on an E-STOP packet or a fall.
- **Match flow** ([play.py](play.py)): optional free kick (one robot kicks a placed ball with a trained leg-kick
  policy) → kickoff walk → 3-2-1 → play → goal → restart → full time. A fall, a lost link (5 s) or a lost camera
  (3 s) pauses the match and keeps the score.
- **Operator screen** ([ui/play.html](ui/play.html), served at `/`): STOP ALL / E-STOP ALL, the live field, Start /
  Pause / Restart / End, one card per robot (Home, Ready, Get up, battery, link) and a camera card. Every button is
  an operation in [ops.py](ops.py), so the screen, the command line ([ctl.py](ctl.py)) and agents share one list.
- **Robot side** ([robot/](robot/README.md)): `fcctl.sh` starts and stops the walker stack and the bridge. **Home**
  finds the leg zero positions (robot on its stand). **Ready** stands it up and starts the bridge (robot on the floor).

## Principles that shaped it

- **Floor results decide.** The sim is a quick sanity check, not evidence. Every claim is labelled **robot** /
  **device-free** / **sim** ([STATUS](STATUS.md)); say plainly what is untested.
- **Root cause, not patches.** Break a symptom down by cause from the run logs and fix why it broke. A stopgap
  (rate limit, hold, hysteresis) is a flag that defaults off.
- **Simplicity.** Deletions over rewrites; no new layers, modes or settings without a measured gain.
- **Safety first.** Robots never move unexpectedly; Ready never homes; an operator E-STOP never clears by itself.
- **One operator.** Shrish runs every hardware step; agents prepare software, read run folders and keep the docs.
- **Always a working version.** Improve up to the demo, conservatively; new behaviour lands off by default.
- **Don't trust claims, check them**: against code, logs and run folders. That includes these docs.

## Ground truth about the setup

- **Field**: the size is per site; the camera fit measures it between the corner-tag centres. At the demo
  3.19 × 2.91 m, goal mouth 1.27 m ([config/field.json](config/field.json)). The corner tags are raised 0.311 m
  (`eye_field_tag_height`).
- **Camera**: a phone overhead on its 0.5× lens, on a USB cable (over Wi-Fi it wrecked the robot link).
- **Balls**: purple (radius 0.089 m) and orange (0.103 m); both were used on Dec 3.
- **Run folders** (`fc/runs/<UTC>-<test>/`) hold each run's events, summary and video. They stay on the laptop that
  made them and are not in git. The owner's were all deleted at the wrap-up (Dec 4), so the run IDs cited in these
  docs name folders that no longer exist: what the docs quote from them is the record.

## Where everything lives

All paths are under `final_project/fc/`.

| Path | What it is |
| --- | --- |
| [STATUS.md](STATUS.md) | What works and how each claim was verified; the demo-day record |
| [DEMO.md](DEMO.md) | The show plan as run, and the one open-threads list (future work) |
| [RUNBOOK.md](RUNBOOK.md) | Floor procedure: stops, checklist, free kick, camera lens, network |
| [README.md](README.md) | App usage: commands, screens, tests on the bench, params and presets |
| [SPEC.md](SPEC.md) | The contract: shared types, wire protocol, safety rules |
| [run.sh](run.sh) | Launcher: makes the Python environment, starts the app (`sim` or `camera`) or `net` commands |
| [app.py](app.py) | The 30 Hz loop, the HTTP server, robot operations over ssh, test pipelines |
| [brain.py](brain.py) | Decisions: `Brain` (one robot), `Coach` (who attacks), `shape()` (limits) |
| [play.py](play.py) | Match flow, free kick, warm-up, robot card states, ticker and banner wording |
| [eye.py](eye.py) | Camera → `World`: field fit from corner tags, robot and ball tracking, camera reconnect |
| [link.py](link.py) | `Cmd` → signed UDP packets; acks, link health, E-STOP burst |
| [sim.py](sim.py), [sim_eval.py](sim_eval.py) | The 2D simulator with measured errors; batch matches for comparing settings |
| [core.py](core.py) | Shared types (`Pose`, `Ball`, `World`, `Cmd`, `Field`) and config loaders |
| [ops.py](ops.py) | The one list of operations the app accepts (UI, `fc.ctl`, agents) |
| [ctl.py](ctl.py) | Command line for a running app: `python -m fc.ctl status`, `op`, `test`, `set`, ... |
| [runlog.py](runlog.py), [media.py](media.py) | Run folders (events, summary); run video and onboard camera feeds |
| [goals.py](goals.py), [ballcal.py](ballcal.py), [ballvel.py](ballvel.py) | Goal-mouth edits; ball colour pick; ball velocity and rolling fit |
| [ui/](ui/) | `play.html` (the operator screen), `index.html` (the test bench `/ops`), `kit/` (shared CSS and JS) |
| [config/](config/) | `params.json`, `presets/` (`play`, `slow`, `gallop`), `field.json`, `robots.json`, `robots/` (tag mounts), `venues.json` (Wi-Fi), ball colours. Git-ignored: `link.key` (the link key) and `eye_cal.json` (camera fit) |
| [tools/](tools/) | `fcnet.py` (robot Wi-Fi from the laptop), `awdl_guard*.sh` (Mac Wi-Fi fix), replay and benchmark scripts, `free_kick_u5.py` (an earlier stand-alone free-kick runner) |
| [sessions/](sessions/) | `S1.batch`: the Nov 24 first floor session as a `fc.ctl` batch (historical) |
| [tests/](tests/) | Laptop-side tests (pytest, plus `js/` for the screen's JavaScript) |
| [robot/README.md](robot/README.md) | The Pi side, in full |
| [robot/fcctl.sh](robot/fcctl.sh) | On the Pi: `status`, `ready`, `getup`, `down`, `estop`, `start`, `stop`, bridge and IMU commands |
| [robot/drive_bridge.py](robot/drive_bridge.py) | On the Pi: packets → walker commands; dead-man, holds, E-STOP, kick sequence |
| [robot/stage.sh](robot/stage.sh), [robot/sha_check.sh](robot/sha_check.sh) | Copy `robot/` to a Pi; verify the copy matches |
| [robot/net.sh](robot/net.sh), [robot/visitor.sh](robot/visitor.sh), [robot/dispatcher/](robot/dispatcher/) | Pi Wi-Fi: saved networks, join, Stanford Visitor sign-in |
| [robot/stack_overlay.py](robot/stack_overlay.py), [robot/profiles/](robot/profiles/), [robot/policies/](robot/policies/) | Per-start walker options (speed cap, kick slot); the stock stack profile; the leg-kick policy |
| [robot/rosq.py](robot/rosq.py), [robot/readiness.py](robot/readiness.py), [robot/heat.py](robot/heat.py), [robot/touch.sh](robot/touch.sh), [robot/camstream.py](robot/camstream.py), [robot/keygen.py](robot/keygen.py) | ROS queries; status phase; heat readout; touchscreen switch; onboard camera stream; link-key maker |
| [robot/imu_health.py](robot/imu_health.py), [robot/imu_test.py](robot/imu_test.py), [robot/imu/](robot/imu/) | IMU fault detection, the driver patch and the levelling tool |
| [robot/provision/](robot/provision/PROVISION.md), [robot/boot/](robot/boot/README.md), [robot/sim/](robot/sim/) | Setting up a second robot; a power-on service (not installed); a lie-down physics check |
| [robot/tests/](robot/tests/) | Pi-side tests; `test_fcctl.py` and `test_estop_ros.py` need Linux (Docker) |
| [notes/](notes/) | Dated design notes and root-cause analyses; each starts with a status line saying whether it is current |
| [../overhead_perception/](../overhead_perception/README.md) | The camera library `eye.py` builds on |

## Run it (no robot needed)

Needs Python 3.12 (`brew install python@3.12`). From `final_project/`:

```sh
fc/run.sh                                        # sim; open http://127.0.0.1:8800/ and press Start
../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests                       # pre-push set, ~1.5 min
../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests   # everything, ~5 min
```

The first `fc/run.sh` creates `../.venv-fc` from [requirements.txt](requirements.txt). `--fast` skips the slow tests
listed in [../conftest.py](../conftest.py). A few tests timed by the wall clock fail on a busy machine and pass
when run alone ([DEMO (d) 1](DEMO.md#d-software)). The exact code of the demo: `git checkout demo-2026-12-03`.

Real robots need the link key, ssh access to the Pis and the hardware: [README "Quickstart"](README.md#quickstart),
then [RUNBOOK](RUNBOOK.md). Know the stops first.

## Read next

1. [STATUS.md](STATUS.md): what is proven, and by what.
2. [brain.py](brain.py)'s module doc: how a robot decides. Then [SPEC.md](SPEC.md) for the wire contract.
3. [DEMO.md "Open threads"](DEMO.md#open-threads-future-work): what is left, if you pick this up.
4. Working in the repo (git, docs, robot safety): [AGENTS.md](../../AGENTS.md).

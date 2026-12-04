# fc: the Pupper FC contract

What the parts of Pupper FC promise each other: shared types, module interfaces, the laptop → Pi wire protocol and the
safety rules. Two Puppers play soccer against each other, each switching between offense and defense.

**Status: finished.** This is the contract of the release demoed Dec 3, 2026 (tag `demo-2026-12-03`). New here:
[HANDOFF.md](HANDOFF.md) first. Usage: [README.md](README.md). Pi side: [robot/README.md](robot/README.md).

Principles: small modular primitives; the same brain drives sim and robots; every
physical test is a pipeline run from the UI that logs itself; cheap knobs are
parameters, not forks.

## Pipeline

```
camera (fieldcam) ─┐
                   ├─> World ─> brain.decide() per robot ─> Cmd ─> link (UDP) ─> Pi drive_bridge ─> cmd_vel mux ─> walker
sim ───────────────┘                                          └──> sim (same Cmd)
```

One laptop process (`python -m fc.app`) owns the loop at 30 Hz and serves the UI.

## Conventions

- SI units: metres, radians, seconds. Angles wrapped to (-pi, pi].
- Field frame: origin at field centre, +x toward the east goal, +y left (north),
  matching `overhead_perception/fieldcam`. Robot body frame: +x forward, +y left.
- Time: laptop `time.monotonic()`. Observations carry their capture time.
- Teams: `blue` defends the west goal (x<0) and attacks east; `red` the reverse.

## Shared types (`fc/core.py`, the only cross-lane contract)

- `Pose(x, y, yaw)`; `Ball(x, y, vx, vy, t)`; `RobotObs(id, pose, t)`.
- `Field(length, width, goal_width, ...)`: one live object shared by brain, referee, match flow and UI.
  `fc/config/field.json` gives goal mouth, ball and robot radius, and the fallback size; with
  `field_from_camera` (default on) length and width come from the corner-tag calibration.
- `World(t, ball: Ball|None, robots: dict[str, RobotObs])`.
- `Cmd(vx, vy, wz, tag)` in body frame; `Cmd.stop()` is zero.
- `Params`: flat dict of named knobs loaded from `fc/config/params.json`, editable
  live from the UI. Every tunable lives here (speeds, gains, contact mode, role
  hysteresis, heading-hold flag, ...).

## Modules

One line per file: [HANDOFF "Where everything lives"](HANDOFF.md#where-everything-lives). The ones this contract binds:

| Module | Role |
| --- | --- |
| `core.py`, `config/` | shared types and settings files |
| `brain.py` | `Brain(cfg, field).decide(world, params) -> (Cmd, debug)`; roles attack/defend/auto/goto; `Coach(brains, field).update(world, params)` -> per-robot params (1v1 tasks) |
| `sim.py` | 2 robots + ball kinematics with injected real errors; consumes `Cmd`, produces `World` |
| `eye.py` | fieldcam camera → `World` |
| `link.py` | `Cmd` → UDP packet to each Pi; heartbeat/ack status |
| `app.py`, `ops.py`, `ui/` | loop, the list of operations, HTTP UI (operator screen `/`, test bench `/ops`), test pipelines |
| `runlog.py`, `ctl.py` | run folders; command line for a running app |
| `play.py`, `media.py` | match flow, ticker, banners, health lights; onboard feeds, run video |
| `robot/` | Pi side: `drive_bridge.py`, profile start/stop scripts, IMU health |

## Wire protocol (laptop → Pi), UDP port 9870, JSON per datagram

`{"v":2,"robot":id,"sid":hex,"seq":int,"t":float,"vx":m/s,"vy":m/s,"wz":rad/s,"ttl":s,"mac":hex}`

`mac` = HMAC-SHA256 with the shared key over the canonical JSON of all other fields
(sorted keys, `,`/`:` separators). Key: laptop `fc/config/link.key` (gitignored; made
by `python -m fc.robot.keygen`), Pi `~/fc-v1/robot/link.key` (0600; placed by `stage.sh`,
the bridge refuses to start without it). `sid` is random per laptop process; `seq`
counts from 1 per robot within it; `t` is laptop wall time.

The bridge (`--robot-id`, optional `--allow-from`) drops, counts and never acks: bad
MAC, other `robot`, `seq` ≤ last accepted in the session, a retired `sid`, or `t` more
than 2 s behind the newest accepted `t` (Pi and laptop clocks are never compared). A
new `sid` with a valid MAC starts a new session (laptop restart). It publishes a Twist
at 50 Hz while the latest packet is younger than `ttl` (default 0.25 s), then zero once
and silence. Signed reply to accepted packets:
`{"v":2,"robot":id,"sid":..,"ack":seq,"ok":true,"imu":{...},"profile":name,"bridge":{stats},"mac":..}`;
the laptop ignores acks with a bad MAC, other robot/sid, or old seq and shows `auth`
(`ok|missing_key|bad_ack`) per robot. Optional (Nov 25, additive, under the MAC):
`"gz":{"wz":rad/s,"yaw":rad,"n":int,"ms":int}` = IMU body z rate, integral of the world-vertical
rate since bridge start, samples integrated, sample age; omitted while the IMU is bad/stalled. Laptops
without it ignore the field; bridges without it get the commanded-turn heading. Residual risk: a bridge restart forgets retired
sessions, so a recorded session could be replayed until the laptop sends again.

**Leg kick (Dec 2, additive, `v` stays 2, off unless the stack started with `--kick on`).** A packet may carry
`"kick": {"id": "<[A-Za-z0-9_.-]{1,32}>", "side": "left"|"right"[, "fire": bool]}` (request; `fire` false = switch
in and hold the kick pose, phase `armed`, until the same id comes with `fire` true; absent = true) or
`"kick": {"id": "...", "abort": true}`
under the MAC. A packet with `kick` has `vx = vy = wz = 0`: the bridge refuses nonzero motion with `kick`, any
other key, side or id as a bad packet (`bad_kick`, not acked). `estop: true` wins over `kick`. A NEW id (not among
the last 32 ids this bridge process took) starts one kick if every precondition holds (robot/README.md "Free-kick leg kick"), else
that id ends `refused`. The same id again does nothing; a new id while a kick runs waits until it ends. An abort
for the running id switches back to the walker at once. Packets without `kick` never change a running kick: after
laptop loss the clip finishes and the bridge returns to the walker by itself. The laptop repeats the request in
every packet while it wants the kick (UDP can lose packets).
Ack (once any id was seen; it keeps the last id's final state until a new id):
`"kick": {"id", "side", "phase", "ok", "why", "ms"}`, `phase` in
`switching|blending|armed|playing|returning|done|aborted|failed|refused` (terminal: `done`, `aborted`, `failed`,
`refused`), `ok` true only for `done`, false for the other terminal phases, null while running; `why` = short
reason or null; `ms` = ms since the bridge took the id. The ack `bridge` block adds `"kick_ctl"`: the kick
controller name, or null (no kick controller: every request ends `refused`). While a kick runs the ack `hold`
is `"kick"` (zero motion). Older bridges ignore `kick` and send no `kick_ctl`: the laptop must not wait for them.

## Safety (never relaxed)

Gamepad has mux priority; mux 500 ms timeout; bridge ttl dead-man; UI Stop and
keyboard space stop all robots; speed caps in params with hard ceilings in
`link.py`; bridge accepts only authenticated packets for its own robot id;
joint/current limits untouched.

## Runs

Each run writes `fc/runs/<UTC timestamp>-<test>/` (gitignored): `params.json`,
`events.jsonl` (world, cmds, acks at loop rate), `summary.json`, and with the camera source `overhead.mp4`.

## Python interfaces (fixed for v1 lanes)

- `fc.brain.Brain(cfg: RobotCfg, field: Field)`;
  `.decide(world: World, params: dict) -> tuple[Cmd, dict]`. Debug dict keys:
  `role` (attack|defend|idle), `phase` (str), `target` ([x, y] or null), free extras.
- `fc.sim.Sim(field: Field, robots: list[RobotCfg], params: dict, seed: int = 0)`;
  `.reset(scenario: str = "kickoff")`, `.step(cmds: dict[str, Cmd], dt: float)`,
  `.observe(now: float) -> World` (delayed, noisy), `.truth() -> dict` (exact
  poses/ball for drawing), `.events: list[dict]` (goals, out of bounds).
- `fc.link.Link(robots: list[RobotCfg], params: dict)`; `.send(cmds: dict[str, Cmd])`,
  `.status() -> dict[str, dict]` (last ack age, imu health, profile), `.stop_all()`.
- `fc.eye.Eye(field: Field, robots: list[RobotCfg], params: dict)`; `.start()`,
  `.latest() -> World | None`, `.jpeg() -> bytes | None` (annotated frame).
- `fc.robot.imu_health.ImuHealth(params: dict)`;
  `.update(t, quat_xyzw, gyro_xyz, cmd_zero: bool, accel_xyz=None)`, `.summary() -> dict` with
  `tilt_deg, pulse_density, bias_x, stale_ms, frozen_ms, gap_max_ms, level` (ok|warn|bad), `bad_cause`
  tilt|stale|frozen. `stale_ms` = since the last message arrived; `frozen_ms` = since the values last changed
  (warn 200 ms, bad 500 ms, any command).
- Bridge ack `imu_lie` (null or `{phase: fired|switching|lowering|r3, reason: imu_<cause>, why}`): the bridge
  latched and is laying the robot down after a sustained bad IMU (robot/README.md "IMU lie-down").
- `RobotCfg.cam_url` (optional, default ""): onboard camera MJPEG URL for the Play screen; the app replaces its host with the robot's resolved control address.
- Pi control (run by the app over ssh): `~/fc-v1/robot/fcctl.sh` with
  `status` (prints one JSON line, incl. `phase` off|starting|homed|standing|ready|fault),
  `ready [profile] [--confirm] [--no-home]` (JSON lines; homed → standing → bridge; homes only with `--confirm`;
  `--no-home`, sent by the app unless Home: no stack → refused, exit 7 `at:"not_homed"`),
  `down [--keep-stack]`, `start <profile> --confirm` (may home the legs),
  `stop`, `bridge start [--robot-id ID]|stop`, `imu-test <seconds>` (format: `robot/README.md`). Staged by
  `fc/robot/stage.sh <host>` (rsync into `~/fc-v1/` only, plus `link.key` and `robot_id`).

## v1.1 additions (Nov 24)

- **E-stop over the link**: a signed packet may carry `"estop": true` (all motion fields zero). The bridge
  then immediately does the stock R3 action locally (deactivate the leg controllers; legs damp, robot
  drops) and latches: it ignores motion until `fcctl.sh ready ... --confirm` re-arms. Acks carry
  `"estopped": bool` and, while latched, `"legs_off": bool` (the controller manager confirmed no leg controller
  active). The laptop sends an estop burst (e.g. 5 packets, 20 ms apart). With no bridge acks, or a
  Home / Ready / Get up in flight, the laptop also cancels that op and runs `fcctl.sh estop` over ssh (same latch
  file, kills the running ready, legs off via the bridge's SIGUSR2 or rosq, or stops a homing stack;
  [robot/README](robot/README.md#e-stop-and-fallen-cutoff-spec-v11)).
- **Fallen-robot cutoff**: the bridge also does the R3 action if ImuHealth reports a sustained tilt beyond
  `fallen_tilt_deg` (default 45°) — a fallen robot must not keep driving its legs.
- **Laptop loss**: unchanged — bridge ttl and mux timeout zero the command; the robot stands still.
- **Stack options** for `fcctl.sh start|ready <profile>`: `--speed-cap <0.30..1.50>` (walker speed caps,
  default stock 0.49), `--back-cap <0.30..0.60>` (walker `max_vx_backward`, default stock 0.3, at most the
  effective speed cap) and `--heading-hold on|off` (default on), applied by one per-start overlay under the
  run dir. `stock_hh0` stays as an alias. `status` reports `speed_cap`, `back_cap` and `heading_hold`;
  on a robot the laptop's backward clamp (`brain.shape` `max_vx_back`) follows the reported `back_cap`.
  stock also takes `--lean on|off` (default on: no foxglove_bridge, no onboard camera node) and `--camera on|off`
  (default off); `status` adds `lean`, `camera`, `not_launched` and `heat` (governor, MHz, fan, top 5 processes).
  stock also takes `--kick on|off` (default off): the course student slot `neural_controller_student` runs the leg kick
  (pinned policy `robot/policies/leg_kick.json`); `stack.json` records it as `kick` (null when off), `status`
  reports `"kick": "on"|"off"`, and `bridge start` then passes `--kick neural_controller_student` (kick requests
  above). `ready` on a running stack refuses a different `--kick` (down first).
- Presets may set `_stack: {"speed_cap": 0.8, "back_cap": 0.45, "heading_hold": "off"}`; the app passes them to
  `ready` (`ctl ready <robot> --home --back-cap X` overrides `back_cap` for one start).

"""Shared types: the only contract between fc modules. SI units, field frame (see SPEC.md).

Data flow: eye.py (camera) or sim.py builds a World each tick; brain.py turns World + params into one Cmd per robot;
link.py sends the Cmd to the robot's Pi, or sim.py consumes it. Also the loaders for fc/config/*.json.

Units and frames (SPEC.md "Conventions"): metres, radians, seconds; angles wrapped to (-pi, pi].
Field frame: origin at the field centre, +x toward the east goal, +y north; yaw 0 faces +x, counter-clockwise positive.
Body frame (Cmd): +x forward, +y left. Times are laptop time.monotonic() seconds.
Teams: blue defends the west goal (x < 0) and attacks east; red the reverse.
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

CONFIG = Path(__file__).parent / "config"


def wrap(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Pose:
    """A robot's body centre and heading in the field frame: x, y in metres, yaw in radians (0 = facing +x)."""
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Ball:
    """Ball centre (m) and velocity (m/s) in the field frame. From the camera both come out of the velocity
    estimator (ballvel.py); the sim adds noise to its true values."""
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    t: float = 0.0  # capture time (time.monotonic(); the eye subtracts eye_latency_s from the receive time)


@dataclass(frozen=True)
class RobotObs:
    """One robot as last observed. The eye keeps the last observation for a while after the tag is lost, so `t` can be
    old: consumers compare it with World.t (the app zeroes a robot not seen for stale_stop_s)."""
    id: str
    pose: Pose
    t: float  # capture time of the position
    # Optional (Nov 25, eye blob tracking): how the position was measured and how old the heading is.
    src: str = "tag"            # "tag" (decoded) | "blob" (coloured tag board, heading carried); sim.py leaves "tag"
    yaw_t: float | None = None  # capture time of the last decoded-tag heading (None = same as t)
    yaw_conf: float = 1.0       # 1 = decoded tag this frame; lower = heading carried by commands / travel


@dataclass(frozen=True)
class World:
    """One snapshot of the field: what the brain decides on. `ball` is None when it is not (or no longer) seen; a robot
    never seen, or lost for longer than the eye keeps it (eye.py KEEP_ROBOT_S), is missing from `robots`."""
    t: float  # time this snapshot was assembled (the app sets it to the tick's "now": ages are measured against it)
    ball: Ball | None
    robots: dict[str, RobotObs] = field(default_factory=dict)


@dataclass(frozen=True)
class Cmd:
    """A velocity command for one robot's walker, in the robot's body frame (+x forward, +y left, wz counter-clockwise
    positive). `tag` names what produced it ("stale", "teleop", a brain phase, ...): for logs and Metrics only, it is
    not sent to the robot."""
    vx: float = 0.0  # body frame, m/s
    vy: float = 0.0
    wz: float = 0.0  # rad/s
    tag: str = ""

    @staticmethod
    def stop(tag: str = "stop") -> "Cmd":
        """Zero speed in every axis (the robot stands still; this is not the E-STOP)."""
        return Cmd(0.0, 0.0, 0.0, tag)


@dataclass
class Field:
    """One live object shared by brain, referee, match flow and UI. Only length/width/goal_width change at
    run time (resize from the camera's corner-tag calibration; goal edits, goals.py); everything reads them live."""
    length: float       # goal line to goal line, m
    width: float        # sideline to sideline, m
    goal_width: float   # mouth width, m
    goal_depth: float   # net depth behind the goal line, m
    ball_radius: float
    robot_radius: float  # footprint circle used for clearance

    def goal_center(self, team: str, own: bool) -> tuple[float, float]:
        """Centre of a goal mouth. Blue defends west (x<0)."""
        west = (team == "blue") == own
        return (-self.length / 2 if west else self.length / 2, 0.0)

    def resize(self, length: float, width: float) -> None:
        """Change the size in place, so every holder of this object sees it at once."""
        self.length, self.width = float(length), float(width)


@dataclass(frozen=True)
class RobotCfg:
    """One entry of fc/config/robots.json: who a robot is and how to reach it. Fixed for the life of the process."""
    id: str
    team: str          # "blue" | "red"
    tag: int           # overhead AprilTag id
    host: str          # ssh host / IP of the Pi ("" = sim only)
    profile: str       # robot software profile name
    udp_host: str = ""  # LAN address for control packets ("" = resolve ssh host)
    cam_url: str = ""   # optional onboard camera MJPEG URL (fc/robot/camstream.py), "" = none; the app swaps its
    #                     host for the robot's resolved control address (app.cam_url_for)


def load_field(path: Path = CONFIG / "field.json") -> Field:
    """Field geometry keys only (field.json also holds the operator's "goal_edit", see goals.py)."""
    return Field(**{k: v for k, v in json.loads(path.read_text()).items() if k in Field.__dataclass_fields__})


def load_params(path: Path = CONFIG / "params.json") -> dict:
    """The saved knobs only. The app layers them over the code defaults (app.py PARAM_FALLBACKS, BRAIN_DEFAULTS)."""
    return json.loads(path.read_text())


def load_robots(path: Path = CONFIG / "robots.json") -> list[RobotCfg]:
    """robots.json -> RobotCfg list. Strict: a key RobotCfg does not declare raises TypeError (the app's own loader,
    app.load_robot_config, drops unknown keys instead)."""
    return [RobotCfg(**r) for r in json.loads(path.read_text())]


# ---- per-robot overrides (calibration of one physical robot) -------------------------------------
ROBOTS_DIR = CONFIG / "robots"
ROBOT_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,32}$")   # same rule as robot/stage.sh


def _kind(v) -> str:
    """Type name for the override check: int and float both count as "number"; bool is tested first because a
    Python bool is also an int."""
    if isinstance(v, bool):
        return "bool"
    if isinstance(v, (int, float)):
        return "number"
    return type(v).__name__


def load_robot_overrides(robot_id: str, root: Path = ROBOTS_DIR, known: dict | None = None) -> dict:
    """Keys from `<root>/<robot_id>.json` that override the shared params for that one robot.

    No file -> {} (a robot without calibration runs on the shared params). Keys starting with "_"
    are notes (e.g. `_note`, `_measured`) and are dropped. With `known` (the params dict the
    overrides apply to), every key must already exist there with the same kind of value
    (number / str / bool), so a typo or a wrong type fails loudly instead of being ignored.
    Raises ValueError with the file and key on any problem."""
    if not ROBOT_ID_RE.match(robot_id or ""):
        raise ValueError(f"bad robot id {robot_id!r}")
    path = Path(root) / f"{robot_id}.json"
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text())
    except json.JSONDecodeError as e:
        raise ValueError(f"{path}: not valid JSON ({e})") from e
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")
    out = {k: v for k, v in data.items() if not k.startswith("_")}
    if known is not None:
        for k, v in out.items():
            if k not in known:
                raise ValueError(f"{path}: unknown param {k!r}")
            if _kind(v) != _kind(known[k]):
                raise ValueError(f"{path}: {k!r} is {_kind(v)}, expected {_kind(known[k])}")
    return out


def robot_params(base: dict, robot_id: str, root: Path = ROBOTS_DIR) -> dict:
    """The params one robot runs with: `base` (shared params, presets applied) + its overrides.
    Overrides describe the hardware, so they win over a preset. `base` is not modified."""
    return {**base, **load_robot_overrides(robot_id, root, known=base)}

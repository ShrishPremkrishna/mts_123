"""Goal edits (Dec 1 floor ask): the operator nudges each goal mouth on the camera view when the fitted field puts it in
the wrong place. Stdlib only.

Two frames:
- camera frame: the field frame the eye fits from the corner tags (length x width, origin at its centre). The eye,
  its overlay homographies and /frame.jpg live here.
- play frame: what brains, Coach, referee, match flow and the UI's world use. Origin midway between the two goal-mouth
  centres, +x from the west mouth to the east mouth. So both goals sit at x = -/+ length/2, y = 0 with mouth width
  goal_width, exactly what every goal rule in brain/app/play assumes; the Field object carries this frame's length.

An edit moves a goal line along x (west_dx / east_dx, + = toward the east end) and its mouth centre along y (west_dy /
east_dy, + = north), in metres in the camera frame; goal_width overrides field.json's mouth width. No edit = the two
frames are the same. The price: the fence moves by the edit in the play frame (a few cm, inside wall_margin_m), and
an edit stops at LIM_M per offset (clamped; nudge() says so). Saved as "goal_edit" in config/field.json; Reset removes
it.

Used by app.py only (ops goals.nudge / goals.save / goals.reset; camera source, idle): App._apply_goals builds the
PlayFrame and resizes the shared Field to its length; App.tick maps every camera World through PlayFrame.world();
App.overlay composes the eye's homographies with PlayFrame.affine(). Pure functions and one frozen dataclass: no
threads, no state; the only file touched is field.json (load_edit / save_edit).
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, replace
from pathlib import Path

from .core import Ball, Pose, World, wrap

KEYS = ("west_dx", "west_dy", "east_dx", "east_dy")
LIM_M = 0.30              # an edit beyond this is a bad calibration, not a goal placement: Fit field instead
WIDTH_M = (0.40, 2.00)    # goal mouth width range
STEP_M, BIG_STEP_M = 0.01, 0.05   # arrow key / Shift+arrow


def clean_edit(d: dict | None) -> dict:
    """A valid edit: known keys only, numbers clamped to their range, zero offsets dropped (so {} = no edit)."""
    out = {}
    for k in KEYS:
        v = (d or {}).get(k)
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
            v = round(max(-LIM_M, min(LIM_M, float(v))), 4)
            if v:
                out[k] = v
    w = (d or {}).get("goal_width")
    if isinstance(w, (int, float)) and not isinstance(w, bool) and math.isfinite(w):
        out["goal_width"] = round(max(WIDTH_M[0], min(WIDTH_M[1], float(w))), 4)
    return out


def nudge(edit: dict, goal: str, dx: float = 0.0, dy: float = 0.0, dw: float = 0.0,
          default_width: float = 1.22) -> tuple[dict, bool]:
    """edit with one goal moved by (dx, dy) and the mouth widened by dw. Returns (new edit, clamped?)."""
    if goal not in ("west", "east"):
        raise ValueError(f"goal must be west or east, got {goal!r}")
    want = dict(edit)
    want[f"{goal}_dx"] = want.get(f"{goal}_dx", 0.0) + dx
    want[f"{goal}_dy"] = want.get(f"{goal}_dy", 0.0) + dy
    if dw:
        want["goal_width"] = want.get("goal_width", default_width) + dw
    out = clean_edit(want)
    if abs(out.get("goal_width", default_width) - default_width) < 1e-6:
        out.pop("goal_width", None)
    clamped = any(abs(want.get(k, 0.0)) > LIM_M + 1e-9 for k in KEYS) or (
        "goal_width" in want and not WIDTH_M[0] - 1e-9 <= want["goal_width"] <= WIDTH_M[1] + 1e-9)
    return out, clamped


def describe(edit: dict) -> str:
    """'west line +3 cm, mouth -2 cm; width 1.30 m' (or 'fitted')."""
    cm = lambda v: f"{100 * v:+.0f} cm"  # noqa: E731
    parts = []
    for g in ("west", "east"):
        bits = [f"line {cm(edit[k])}" for k in (f"{g}_dx",) if k in edit] + \
               [f"mouth {cm(edit[k])}" for k in (f"{g}_dy",) if k in edit]
        if bits:
            parts.append(f"{g} " + ", ".join(bits))
    if "goal_width" in edit:
        parts.append(f"width {edit['goal_width']:.2f} m")
    return "; ".join(parts) or "fitted"


@dataclass(frozen=True)
class PlayFrame:
    """Rigid map between the camera frame and the play frame for a fitted field length and an edit."""
    ox: float = 0.0      # play origin in the camera frame
    oy: float = 0.0
    th: float = 0.0      # play +x direction in the camera frame (rad)
    length: float = 0.0  # goal line to goal line (mouth centre to mouth centre)

    @staticmethod
    def build(fit_length: float, edit: dict) -> "PlayFrame":
        """The play frame for the fitted field length (m, camera frame) and a clean edit: origin midway between the
        two edited mouth centres, +x from the west one to the east one, length = the distance between them."""
        wx, wy = -fit_length / 2 + edit.get("west_dx", 0.0), edit.get("west_dy", 0.0)
        ex, ey = fit_length / 2 + edit.get("east_dx", 0.0), edit.get("east_dy", 0.0)
        return PlayFrame((wx + ex) / 2, (wy + ey) / 2, math.atan2(ey - wy, ex - wx), math.hypot(ex - wx, ey - wy))

    @property
    def identity(self) -> bool:
        """True when both frames coincide (same origin, no rotation); callers then skip the mapping. The length can
        still differ from the fit (goal lines moved by equal and opposite dx)."""
        return abs(self.ox) < 1e-9 and abs(self.oy) < 1e-9 and abs(self.th) < 1e-12

    def to_cam(self, x: float, y: float) -> tuple[float, float]:
        """A play-frame point in the camera frame (m)."""
        c, s = math.cos(self.th), math.sin(self.th)
        return self.ox + c * x - s * y, self.oy + s * x + c * y

    def to_play(self, x: float, y: float) -> tuple[float, float]:
        """A camera-frame point in the play frame (m): the inverse of to_cam."""
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = x - self.ox, y - self.oy
        return c * dx + s * dy, -s * dx + c * dy

    def world(self, w: World | None) -> World | None:
        """A camera-frame World in the play frame (poses, headings, ball position and velocity)."""
        if w is None or self.identity:
            return w
        c, s = math.cos(self.th), math.sin(self.th)
        robots = {}
        for k, o in w.robots.items():
            x, y = self.to_play(o.pose.x, o.pose.y)
            robots[k] = replace(o, pose=Pose(x, y, wrap(o.pose.yaw - self.th)))
        b = w.ball
        if b is not None:
            x, y = self.to_play(b.x, b.y)
            b = Ball(x, y, c * b.vx + s * b.vy, -s * b.vx + c * b.vy, b.t)
        return replace(w, ball=b, robots=robots)

    def affine(self) -> list[list[float]]:
        """3x3 play (x, y, 1) -> camera (x, y, 1): compose after a camera-frame homography (H @ A)."""
        c, s = math.cos(self.th), math.sin(self.th)
        return [[c, -s, self.ox], [s, c, self.oy], [0.0, 0.0, 1.0]]


def compose(h: list[list[float]], a: list[list[float]]) -> list[list[float]]:
    """3x3 matrix product h @ a."""
    return [[sum(h[i][k] * a[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def geometry(pf: PlayFrame, fit_length: float, width: float, goal_width: float, goal_depth: float,
             margin: float, kickoff_frac: float) -> dict:
    """What the camera views draw, in the play frame: the fitted fence, the keep-in band (the field shrunk by the brain's
    wall margin), centre line + spot, both goal mouths with posts, kickoff spots."""
    L, hw, g = pf.length / 2, width / 2, goal_width / 2
    fl, fw = fit_length / 2, width / 2
    fence = [list(pf.to_play(x, y)) for x, y in ((-fl, -fw), (fl, -fw), (fl, fw), (-fl, fw))]
    keep = [[sx * (L - margin), sy * (hw - margin)] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    goals = {}
    for name, sx, team in (("west", -1, "blue"), ("east", 1, "red")):
        goals[name] = {"team": team, "x": sx * L, "posts": [[sx * L, -g], [sx * L, g]],
                       "box": [[sx * L, -g], [sx * (L + goal_depth), -g], [sx * (L + goal_depth), g], [sx * L, g]]}
    return {"fence": fence, "keepin": keep, "margin": margin, "centre": [[0.0, -hw], [0.0, hw]], "circle_r": 0.25,
            "goals": goals, "kickoff": {"blue": [-kickoff_frac * 2 * L, 0.0], "red": [kickoff_frac * 2 * L, 0.0]}}


def load_edit(path: Path) -> dict:
    """The saved edit in field.json ({} = none or unreadable)."""
    try:
        return clean_edit(json.loads(Path(path).read_text()).get("goal_edit"))
    except (OSError, ValueError, AttributeError):
        return {}


def save_edit(path: Path, edit: dict) -> None:
    """Write the edit into field.json as "goal_edit" (removed when empty); every other key is kept as it was."""
    path = Path(path)
    data = json.loads(path.read_text())
    if edit:
        data["goal_edit"] = clean_edit(edit)
    else:
        data.pop("goal_edit", None)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    os.replace(tmp, path)

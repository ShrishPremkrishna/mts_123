"""Jersey plate: robot pose from two flat colour patches seen by the overhead camera (no tag).

The plate sits on the tag mount (height eye_tag_height): a team-colour patch at the back and a
front band (lime) at the nose. Position = back-patch centre (+ offset along the heading),
heading = back centre -> front centre. Design and colour choice: fc/notes/jersey.md.

Pure functions (numpy + cv2) so they test without a camera. `to_world` maps full-frame pixels
to metres on the plate's plane (Eye: cam.pixel_to_plane at the plate height), so the size and
distance checks are in metres and hold anywhere in the oblique picture.

Rules (borrowed from fieldcam/team_colors.py): a patch is a filled outer contour (a ring of
colour around a tag counts as one patch), compact (solidity, aspect), with a plausible area in
m^2. A back patch needs exactly one front blob at the expected distance; two or more is
ambiguous and gives nothing. Of several backs with a front, the ones near the expected position
count; of those the biggest wins if clearly bigger, else nothing. Nothing is better than a wrong heading: no pose = the robot
goes stale and stops.

OpenCV HSV: H 0..179 (a circle), S and V 0..255.
"""
from __future__ import annotations

import collections
import json
import math
import threading
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

DEFAULT_TEAMS = {
    "blue": [{"lo": [98, 110, 60], "hi": [124, 255, 255]}],
    "red": [{"lo": [0, 150, 70], "hi": [7, 255, 255]}, {"lo": [173, 150, 70], "hi": [179, 255, 255]}],
}
# Green-leaning fluorescent lime. Goal frames measure H 27-32, the robot's green part H ~73.
DEFAULT_FRONT = [{"lo": [33, 110, 90], "hi": [52, 255, 255]}]

BACK_AREA_M2 = (0.003, 0.06)    # ~5.5 cm to ~24 cm square
FRONT_AREA_M2 = (0.0006, 0.02)  # ~2.5 cm to ~14 cm square
FRONT_TOL = 0.45                # accepted back->front distance: front_m * (1 +- FRONT_TOL)
MIN_SOLIDITY = 0.6              # area / convex hull area (rejects lines and ragged noise)
MAX_ASPECT = 5.0                # long / short side of the min-area rectangle
NEAR_M = 0.35                   # with several candidates, take the one this close to `near`
BIGGER = 1.6                    # ...else the biggest back patch, if this many times the next (the
                                # robot's blue face screen is ~45 cm^2 next to a ~140 cm^2 plate)
MIN_PX = 6.0                    # contours smaller than this (px^2 at the searched scale) are noise
THIN_M = 0.012                  # colour lines thinner than ~this are erased (carpet stripes are thin)


@dataclass(frozen=True)
class Blob:
    uv: tuple[float, float]       # full-frame pixel centre
    xy: tuple[float, float]       # metres on the plate plane
    area_m2: float
    solidity: float


@dataclass(frozen=True)
class Sighting:
    back_uv: tuple[float, float]
    front_uv: tuple[float, float]
    back_xy: tuple[float, float]
    front_xy: tuple[float, float]
    score: float                  # shape and distance fit in [0, 1]; not a probability


def mask(hsv: np.ndarray, ranges: list[dict], thin_px: int = 3) -> np.ndarray:
    """Pixels in any range, pinholes closed, every outer outline filled (a thin colour ring
    around a tag becomes a solid patch), then opened: lines thinner than thin_px (carpet
    stripes, alone or touching a patch) are erased while filled patches survive."""
    m = np.zeros(hsv.shape[:2], np.uint8)
    for r in ranges:
        m |= cv2.inRange(hsv, np.array(r["lo"], np.uint8), np.array(r["hi"], np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cv2.drawContours(m, cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], -1, 255, cv2.FILLED)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (thin_px, thin_px))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, k)


def blobs(m: np.ndarray, to_world, area_m2: tuple[float, float], offset=(0.0, 0.0), scale: float = 1.0) -> list[Blob]:
    """Compact filled outer contours of mask `m` whose area in m^2 is inside `area_m2`.
    `m` is a crop at `scale` of the full frame whose top-left full-frame pixel is `offset`."""
    found = []
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        a = cv2.contourArea(c)
        if a < MIN_PX:
            continue
        hull = cv2.contourArea(cv2.convexHull(c))
        (_, (w, h), _) = cv2.minAreaRect(c)
        if a / max(hull, 1e-9) < MIN_SOLIDITY or max(w, h) / max(min(w, h), 1.0) > MAX_ASPECT:
            continue
        mo = cv2.moments(c)
        u = (mo["m10"] / mo["m00"] + 0.5) / scale - 0.5 + offset[0]
        v = (mo["m01"] / mo["m00"] + 0.5) / scale - 0.5 + offset[1]
        found.append(((u, v), a / scale ** 2, a / hull))
    if not found:
        return []
    uv = np.array([f[0] for f in found], float)
    w = np.asarray(to_world(np.vstack([uv, uv + [1.0, 0.0], uv + [0.0, 1.0]])), float).reshape(-1, 2)
    n = len(found)
    p0, du, dv = w[:n], w[n:2 * n] - w[:n], w[2 * n:] - w[:n]
    m2_per_px = np.abs(du[:, 0] * dv[:, 1] - du[:, 1] * dv[:, 0])
    out = []
    for i, ((u, v), a_px, sol) in enumerate(found):
        am = float(a_px * m2_per_px[i])
        if area_m2[0] <= am <= area_m2[1]:
            out.append(Blob((float(u), float(v)), (float(p0[i, 0]), float(p0[i, 1])), am, float(sol)))
    return out


def find(bgr: np.ndarray, team: list[dict], front: list[dict], to_world, *, front_m: float = 0.09,
         offset=(0.0, 0.0), scale: float = 1.0, near: tuple[float, float] | None = None) -> Sighting | None:
    """The one unambiguous plate of this team colour in `bgr` (a crop at `scale` whose top-left
    full-frame pixel is `offset`), or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, w = hsv.shape[:2]
    c = np.array([offset[0] + w / 2 / scale, offset[1] + h / 2 / scale])
    p = np.asarray(to_world(np.array([c, c + [10.0, 0.0]])), float).reshape(-1, 2)
    px_per_m = 10.0 * scale / max(float(np.linalg.norm(p[1] - p[0])), 1e-9)
    thin = max(3, int(THIN_M * px_per_m) | 1)
    backs = blobs(mask(hsv, team, thin), to_world, BACK_AREA_M2, offset, scale)
    if not backs:
        return None
    fronts = blobs(mask(hsv, front, thin), to_world, FRONT_AREA_M2, offset, scale)
    tol = FRONT_TOL * front_m
    pairs = []
    for b in backs:
        cands = [(f, math.dist(b.xy, f.xy)) for f in fronts]
        cands = [(f, d) for f, d in cands if abs(d - front_m) <= tol]
        if len(cands) != 1:   # none, or two fronts at the right distance: no trustworthy heading
            continue
        f, d = cands[0]
        fit = 1.0 - abs(d - front_m) / tol
        pairs.append((b.area_m2, Sighting(b.uv, f.uv, b.xy, f.xy, round(b.solidity * f.solidity * fit, 3))))
    if len(pairs) > 1 and near is not None:
        pairs = [p for p in pairs if math.dist(p[1].back_xy, near) <= NEAR_M] or pairs
    pairs.sort(key=lambda p: -p[0])
    if len(pairs) == 1 or (len(pairs) > 1 and pairs[0][0] >= BIGGER * pairs[1][0]):
        return pairs[0][1]
    return None


def pose(s: Sighting, offset_x: float, yaw_offset: float) -> tuple[float, float, float]:
    """Body (x, y, yaw): heading = back -> front + yaw_offset; centre = back centre + offset_x along it."""
    yaw = math.atan2(s.front_xy[1] - s.back_xy[1], s.front_xy[0] - s.back_xy[0]) + yaw_offset
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    return s.back_xy[0] + offset_x * math.cos(yaw), s.back_xy[1] + offset_x * math.sin(yaw), yaw


# ---- colours: config/jersey_colors.json ------------------------------------------------------
def load_colors(path: Path | None) -> dict:
    """{"front": ranges, "teams": {team: ranges}}; defaults fill whatever the file lacks (or no file)."""
    out = {"front": DEFAULT_FRONT, "teams": dict(DEFAULT_TEAMS)}
    if path is None:
        return out
    try:
        raw = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return out
    if raw.get("front"):
        out["front"] = raw["front"]
    out["teams"].update({k: v for k, v in (raw.get("teams") or {}).items() if v})
    return out


def save_colors(path: Path, colors: dict, **meta) -> None:
    Path(path).write_text(json.dumps({**colors, **({"_meta": meta} if meta else {})}, indent=1) + "\n")


# ---- live tracking (Eye hot thread) -----------------------------------------------------------
SEED_KEEP_S = 0.5      # look in a crop around the last sighting this long, then search the field
CROP_HALF_PX = 160     # crop half size at 1920 px wide...
CROP_GROW_PX_S = 400   # ...grown by this per second since the last sighting...
CROP_MAX_HALF_PX = 320  # ...up to this
GLOBAL_SCALE = 0.5     # whole-field search resolution
FLIP_RAD = math.pi / 2  # jersey vs tag heading error above this = a front/back flip
ERR_KEEP = 3000        # comparison samples kept per robot


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _pct(xs: list[float], q: float) -> float | None:
    if not xs:
        return None
    s = sorted(xs)
    return s[min(len(s) - 1, int(q * len(s)))]


class Tracker:
    """Per-robot crop tracking of jersey plates and, in eye_marker "both", jersey-vs-tag stats.
    observe()/compare() run on the Eye hot thread; report()/reset() may come from the app thread
    (the stats lock covers that)."""

    def __init__(self, colors: dict, frame_width: int):
        self.colors = colors
        self.px = frame_width / 1920.0
        self.seeds: dict[str, tuple[float, float, float, tuple[float, float]]] = {}   # rid -> (u, v, t, xy)
        self.last: dict[str, Sighting] = {}     # this frame's sightings (for drawing)
        self._lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self.n = collections.Counter()       # (rid, "frames" | "tag" | "jersey" | "both")
            self.err: dict[str, collections.deque] = collections.defaultdict(lambda: collections.deque(maxlen=ERR_KEEP))

    def observe(self, frame, to_world, roi_mask, teams: dict[str, str], front_m: float, t: float) -> dict[str, Sighting]:
        """{rid: Sighting} for the robots whose plate is seen in this frame. teams: {rid: team}."""
        small = None
        out = {}
        for rid, team in teams.items():
            ranges = self.colors["teams"].get(team)
            if not ranges:
                continue
            s, seed = None, self.seeds.get(rid)
            if seed is not None and t - seed[2] <= SEED_KEEP_S:
                s = self._crop(frame, seed[:2], t - seed[2], ranges, to_world, front_m, seed[3])
            if s is None:
                if small is None:
                    small = cv2.resize(frame, None, fx=GLOBAL_SCALE, fy=GLOBAL_SCALE, interpolation=cv2.INTER_AREA)
                    if roi_mask is not None:
                        roi = cv2.resize(roi_mask, (small.shape[1], small.shape[0]), interpolation=cv2.INTER_NEAREST)
                        small = cv2.bitwise_and(small, small, mask=roi)
                g = find(small, ranges, self.colors["front"], to_world, front_m=front_m, scale=GLOBAL_SCALE)
                if g is not None:   # refine at full resolution
                    s = self._crop(frame, g.back_uv, 0.0, ranges, to_world, front_m, g.back_xy) or g
            if s is not None:
                out[rid] = s
                self.seeds[rid] = (s.back_uv[0], s.back_uv[1], t, s.back_xy)
        self.last = out
        return out

    def _crop(self, frame, centre, dt, ranges, to_world, front_m, near):
        half = min(CROP_HALF_PX + CROP_GROW_PX_S * dt, CROP_MAX_HALF_PX) * self.px
        h, w = frame.shape[:2]
        x0, y0 = max(0, int(centre[0] - half)), max(0, int(centre[1] - half))
        x1, y1 = min(w, int(centre[0] + half)), min(h, int(centre[1] + half))
        if x1 - x0 < 16 or y1 - y0 < 16:
            return None
        return find(frame[y0:y1, x0:x1], ranges, self.colors["front"], to_world, front_m=front_m,
                    offset=(x0, y0), near=near)

    # ---- jersey vs tag ("both") ------------------------------------------------------------
    def compare(self, rid: str, tag_pose: tuple | None, s: Sighting | None, jersey_pose: tuple | None) -> None:
        """Count one frame; with both seen, store the error and what the offsets should be."""
        with self._lock:
            self._compare(rid, tag_pose, s, jersey_pose)

    def _compare(self, rid, tag_pose, s, jersey_pose) -> None:
        self.n[(rid, "frames")] += 1
        self.n[(rid, "tag")] += tag_pose is not None
        self.n[(rid, "jersey")] += s is not None
        if tag_pose is None or s is None or jersey_pose is None:
            return
        self.n[(rid, "both")] += 1
        tx, ty, tyaw = tag_pose
        raw = math.atan2(s.front_xy[1] - s.back_xy[1], s.front_xy[0] - s.back_xy[0])
        dx, dy = tx - s.back_xy[0], ty - s.back_xy[1]
        self.err[rid].append((math.hypot(jersey_pose[0] - tx, jersey_pose[1] - ty), _wrap(jersey_pose[2] - tyaw),
                              _wrap(tyaw - raw), dx * math.cos(tyaw) + dy * math.sin(tyaw)))

    def report(self) -> dict:
        """Per robot: how often each marker was seen, jersey-vs-tag error, suggested offsets."""
        with self._lock:
            counts, errs = dict(self.n), {k: list(v) for k, v in self.err.items()}
        out = {}
        for rid in sorted({k[0] for k in counts}):
            n = max(counts.get((rid, "frames"), 0), 1)
            e = errs.get(rid, [])
            yaw = [abs(math.degrees(x[1])) for x in e]
            r = {"frames": counts.get((rid, "frames"), 0), "tag_frac": round(counts.get((rid, "tag"), 0) / n, 3),
                 "jersey_frac": round(counts.get((rid, "jersey"), 0) / n, 3), "both": counts.get((rid, "both"), 0)}
            if e:
                pos = [x[0] * 100 for x in e]
                yo = math.atan2(sum(math.sin(x[2]) for x in e), sum(math.cos(x[2]) for x in e))
                r.update({"pos_err_cm_p50": round(_pct(pos, 0.5), 1), "pos_err_cm_p95": round(_pct(pos, 0.95), 1),
                          "yaw_err_deg_p50": round(_pct(yaw, 0.5), 1), "yaw_err_deg_p95": round(_pct(yaw, 0.95), 1),
                          "flips": sum(y > math.degrees(FLIP_RAD) for y in yaw),
                          "suggest": {"eye_jersey_yaw_offset_deg": round(math.degrees(yo), 1),
                                      "eye_jersey_offset_x": round(sum(x[3] for x in e) / len(e), 3)}})
            out[rid] = r
        return out

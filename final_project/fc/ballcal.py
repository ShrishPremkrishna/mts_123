"""Ball colour calibration: pick the ball's pixels, turn them into OpenCV HSV ranges.

Pure functions (numpy + cv2) so they test without a camera. The Eye applies the result live
and the app saves it to config/ball_color.json, which the Eye loads at startup (it overrides
fieldcam's default pink range in overhead_perception/config/field.yaml).

OpenCV HSV: H 0..179 (a circle: 179 is next to 0), S and V 0..255.

Map of this file: hsv_ranges / sample_disk / widen_for_coverage / find_blob / count_candidates turn a picture and a
pick into ranges (the Eye's ball_calibrate; robot_calibrate uses hsv_ranges for a tag board's colour); load / save
read and write ball_color.json; the ball-profiles section (ball_profiles.json, field.json "ball_radius",
other_ball, set_eye_radius) and overlap_warnings are called by the app. No threads, sockets or state of its own.
A colour range is a list of boxes {"lo": [h, s, v], "hi": [h, s, v]}, bounds inclusive (cv2.inRange); a hue range
that wraps 179 -> 0 is two boxes. Pixels (u right, v down) and radii in px are those of the picture passed in;
ball radii in the profile files are metres.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

try:   # the calibration needs OpenCV; the profile / overlap helpers below are stdlib only
    import cv2
    import numpy as np
except ImportError:  # pragma: no cover - the app runs from .venv-fc, which has both
    cv2 = np = None

K_MAD = 3.0          # range = median +- K_MAD * 1.4826 * MAD (MAD scaled to a std-dev estimate)
MIN_HALF = (6, 40, 50)   # never narrower than this either side of the median (H, S, V)
S_FLOOR, V_FLOOR = 50, 40  # never accept greyer / darker than this (carpet, shadows)


def _robust(x: np.ndarray, k: float, min_half: float) -> tuple[float, float]:
    """(median, half-width) of x: half = k x 1.4826 x MAD (median absolute deviation), at least min_half. Median and
    MAD instead of mean and std so a few carpet pixels in the sample do not stretch the range."""
    med = float(np.median(x))
    half = max(min_half, k * 1.4826 * float(np.median(np.abs(x - med))))
    return med, half


def hsv_ranges(hsv_pixels: np.ndarray, k: float = K_MAD) -> list[dict]:
    """[{lo: [h, s, v], hi: [h, s, v]}, ...] covering median +- k*MAD of the pixels.

    Hue is circular: the pixels are rotated so their circular mean sits at 90 before the median
    is taken, and a range crossing 0/179 comes back as two ranges. S and V get no upper limit
    (a brighter / more saturated pixel of the same hue is still the ball)."""
    px = np.asarray(hsv_pixels, float).reshape(-1, 3)
    if len(px) < 10:
        raise ValueError(f"only {len(px)} pixels to calibrate from (need >= 10)")
    # hue 0..180 -> angle 0..2 pi, so the mean is taken on the circle (hues 178 and 2 average to 0, not to 90)
    ang = px[:, 0] * (2 * math.pi / 180.0)
    mean_h = (math.degrees(math.atan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2.0) % 180.0
    h_rot = (px[:, 0] - mean_h + 90.0) % 180.0
    hm, hh = _robust(h_rot, k, MIN_HALF[0])
    hh = min(hh, 45.0)                      # a ball is one colour family, not half the wheel
    sm, sh = _robust(px[:, 1], k, MIN_HALF[1])
    vm, vh = _robust(px[:, 2], k, MIN_HALF[2])
    # lower bounds only: median - half, kept inside [S_FLOOR, 230] / [V_FLOOR, 230]
    s_lo = int(max(S_FLOOR, min(sm - sh, 230)))
    v_lo = int(max(V_FLOOR, min(vm - vh, 230)))
    # undo the rotation: back to real hue, which may now be < 0 or > 179 (the range wraps: two boxes below)
    lo_h = hm - hh + mean_h - 90.0
    hi_h = hm + hh + mean_h - 90.0
    lo_h, hi_h = math.floor(lo_h), math.ceil(hi_h)
    if lo_h < 0:
        return [{"lo": [0, s_lo, v_lo], "hi": [int(hi_h), 255, 255]},
                {"lo": [int(lo_h + 180), s_lo, v_lo], "hi": [179, 255, 255]}]
    if hi_h > 179:
        return [{"lo": [int(lo_h), s_lo, v_lo], "hi": [179, 255, 255]},
                {"lo": [0, s_lo, v_lo], "hi": [int(hi_h - 180), 255, 255]}]
    return [{"lo": [int(lo_h), s_lo, v_lo], "hi": [int(hi_h), 255, 255]}]


def sample_disk(bgr: np.ndarray, u: float, v: float, r: float) -> np.ndarray:
    """HSV pixels inside a disk of radius r px around (u, v), keeping the more saturated half
    (so a slightly-off click or a too-big radius does not pull carpet into the range)."""
    h, w = bgr.shape[:2]
    r = max(3.0, r)
    x0, x1 = max(0, int(u - r)), min(w, int(u + r) + 1)
    y0, y1 = max(0, int(v - r)), min(h, int(v + r) + 1)
    if x1 <= x0 or y1 <= y0:
        raise ValueError(f"pixel ({u:.0f}, {v:.0f}) is outside the {w}x{h} frame")
    hsv = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    px = hsv[(xx - u) ** 2 + (yy - v) ** 2 <= r * r].astype(float)
    if len(px) >= 20:
        px = px[px[:, 1] >= np.median(px[:, 1])]
    return px


# Pick coverage (Dec 2 floor): sample_disk keeps the more saturated half of the ball, so a pick's S / V floors sit
# above the ball's shaded rim; a one-pixel orange pick covered 56 % of the ball and the outline fit then locked onto
# an inner ring. widen_for_coverage lowers the floors to what the ball's own pixels need, and backs off before the
# range takes in other things (an S floor of 130 on Dec 2 added a 34,000 px patch of floor). FC_BALL_WIDEN=0: off.
COVER_TARGET = 0.85   # share of the ball's disk the range should cover (Dec 2 hand-widened orange: 91 %)
COVER_DISK = 0.85     # measured inside this fraction of the ball's radius (its outline blends into the floor)
SPILL_AWAY = 1.5      # "outside the ball" = farther than this x radius from its centre
SPILL_MAX = 0.25      # the widening may add at most this x the ball disk's area of in-range pixels outside it


def _in_range(hsv: np.ndarray, colors: list[dict]) -> np.ndarray:
    """Bool mask of the HSV picture's pixels inside any of the colour boxes (bounds inclusive)."""
    m = np.zeros(hsv.shape[:2], bool)
    for c in colors:
        m |= cv2.inRange(hsv, np.array(c["lo"], np.uint8), np.array(c["hi"], np.uint8)) > 0
    return m


def _floors(colors: list[dict], s: float, v: float) -> list[dict]:
    """`colors` with each box's S / V floor lowered to s / v (never raised, never below S_FLOOR / V_FLOOR)."""
    return [{"lo": [c["lo"][0], int(max(S_FLOOR, min(c["lo"][1], s))), int(max(V_FLOOR, min(c["lo"][2], v)))],
             "hi": list(c["hi"])} for c in colors]


def widen_for_coverage(hsv: np.ndarray, u: float, v: float, r: float, colors: list[dict],
                       roi: np.ndarray | None = None, target: float = COVER_TARGET) -> tuple[list[dict], dict]:
    """Lower the S / V floors of `colors` until `target` of the ball's disk (COVER_DISK x r around (u, v), px) is in
    range: the floors come from the S and V of the disk's pixels whose hue is already in range (each channel only as
    low as the ball needs), at the lowest quantile that reaches the target. If that adds more than SPILL_MAX x the
    disk's area of in-range pixels outside the ball (farther than SPILL_AWAY x r, inside roi), the floors move back
    toward the pick's until it does not. Hue never changes. Returns (colors, {"cover_before", "cover", "spill_px"}):
    spill_px = in-range pixels outside the ball the widening added."""
    h, w = hsv.shape[:2]
    yy, xx = np.ogrid[0:h, 0:w]
    d2 = (xx - u) ** 2 + (yy - v) ** 2
    disk = d2 <= (COVER_DISK * r) ** 2
    away = d2 > (SPILL_AWAY * r) ** 2
    if roi is not None:
        away &= roi > 0
    n_disk = int(disk.sum())
    if n_disk < 10:
        return colors, {"cover_before": None, "cover": None, "spill_px": 0}

    def stats(cols):
        """(share of the ball's disk in range, count of in-range pixels outside the ball) for the boxes cols."""
        m = _in_range(hsv, cols)
        return float(m[disk].mean()), int(m[away].sum())

    cov0, spill0 = stats(colors)
    info = {"cover_before": round(cov0, 3), "cover": round(cov0, 3), "spill_px": 0}
    hue_ok = _in_range(hsv, [{"lo": [c["lo"][0], 0, 0], "hi": [c["hi"][0], 255, 255]} for c in colors])
    ball = hsv[disk & hue_ok]
    if cov0 >= target or len(ball) < 10:
        return colors, info
    # a joint S-and-V floor covers >= 1 - 2q of the hue-matched disk; past q 0.05 the pixels left are the outline
    # blending into the floor (Dec 2 replay: q 0 took a purple pick to S 50 / V 66), not ball worth chasing
    for q in (0.15, 0.10, 0.05):
        want = _floors(colors, np.quantile(ball[:, 1], q), np.quantile(ball[:, 2], q))
        if stats(want)[0] >= target:
            break
    # (no quantile reached the target: the q 0.05 floors are used anyway)
    # the first box's floors stand for all: hsv_ranges gives every box of one pick the same S / V floor
    s0, v0 = colors[0]["lo"][1], colors[0]["lo"][2]
    s1, v1 = want[0]["lo"][1], want[0]["lo"][2]
    for f in (1.0, 0.8, 0.6, 0.4, 0.2):       # too much outside the ball: back toward the pick's floors
        cols = _floors(colors, s0 + f * (s1 - s0), v0 + f * (v1 - v0))
        cov, spill = stats(cols)
        if spill - spill0 <= SPILL_MAX * n_disk:
            return cols, {"cover_before": round(cov0, 3), "cover": round(cov, 3), "spill_px": spill - spill0}
    return colors, info


def find_blob(bgr: np.ndarray, roi_mask: np.ndarray | None = None, min_area: float = 30.0,
              max_area: float | None = None) -> tuple[float, float, float] | None:
    """(u, v, radius px) of the most colourful compact blob (inside roi_mask if given), or None.

    Colourful = far from the region's median colour in Lab a/b (so a saturated carpet does not
    count, only things that stand out from it), and not dark. Compact = fills >= 50 % of its
    enclosing circle. Score = mean colour distance of the blob x its saturation."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    region = roi_mask > 0 if roi_mask is not None else np.ones(hsv.shape[:2], bool)
    if not region.any():
        return None
    am, bm = float(np.median(lab[:, :, 1][region])), float(np.median(lab[:, :, 2][region]))
    d = np.hypot(lab[:, :, 1] - am, lab[:, :, 2] - bm)
    # stands out = at least 60 % of the region's 99.5th-percentile colour distance, and never under 20 Lab units
    thr = max(20.0, float(np.percentile(d[region], 99.5)) * 0.6)
    m = ((d >= thr) & (hsv[:, :, 2] >= 50) & (hsv[:, :, 1] >= 60) & region).astype(np.uint8) * 255
    # open removes specks, close fills small holes
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    # default upper size: 2 % of the picture
    max_area = max_area or 0.02 * m.size
    best = None
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        a = cv2.contourArea(c)
        if not min_area <= a <= max_area:
            continue
        (u, v), r = cv2.minEnclosingCircle(c)
        if a < 0.5 * math.pi * r * r:
            continue
        blob = np.zeros(m.shape, np.uint8)
        cv2.drawContours(blob, [c], -1, 255, -1)
        sel = blob > 0
        score = float(d[sel].mean()) * float(hsv[:, :, 1][sel].mean())
        if best is None or score > best[0]:
            best = (score, (float(u), float(v), float(r)))
    return None if best is None else best[1]


def count_candidates(mask: np.ndarray, min_area: float = 30.0) -> int:
    """Connected ball-coloured patches at least min_area px big in a detector mask."""
    n, _, stats, _ = cv2.connectedComponentsWithStats((mask > 0).astype(np.uint8))
    return int(sum(1 for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area))


def load(path: Path) -> list[dict] | None:
    """Colour ranges from a ball_color.json, or None if missing / unreadable / malformed."""
    try:
        cols = json.loads(Path(path).read_text())["colors"]
        ok = [{"lo": [int(x) for x in c["lo"]], "hi": [int(x) for x in c["hi"]]} for c in cols]
        return ok if ok and all(len(c["lo"]) == 3 and len(c["hi"]) == 3 for c in ok) else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save(path: Path, colors: list[dict], **meta) -> None:
    """Write a ball_color.json: {"colors": colors} plus the meta keys given (the app passes how / u / v / k /
    saved). Written in place, no temp file (save_profiles and save_field_radius use one)."""
    Path(path).write_text(json.dumps({"colors": colors, **meta}, indent=1) + "\n")


# ---- ball profiles: several balls saved side by side (config/ball_profiles.json) --------------------------------
# The app switches between them (ops ball.use / ball.radius / ball.pick, the camera card). The ACTIVE ball is also
# written to ball_color.json (colours) and field.json "ball_radius", the files the Eye, brain and sim read at startup,
# so a restart comes back with the ball that was active.
PROFILES = ("purple", "orange")
# A starting guess for an orange ball under the floor lights (OpenCV HSV): pick the colour on the real ball.
ORANGE_GUESS = [{"lo": [5, 120, 120], "hi": [22, 255, 255]}]
ORANGE_RADIUS_GUESS = 0.10   # m; "a bit bigger" than the purple 0.089 m ball, set the measured one with ball.radius
RADIUS_LIMITS = (0.03, 0.20)  # m


def _clean_colors(cols) -> list[dict]:
    """Colour boxes with int values; [] for None or when any box is malformed (not 3 + 3 numbers)."""
    try:
        ok = [{"lo": [int(x) for x in c["lo"]], "hi": [int(x) for x in c["hi"]]} for c in cols or []]
    except (KeyError, TypeError, ValueError):
        return []
    return ok if all(len(c["lo"]) == 3 and len(c["hi"]) == 3 for c in ok) else []


def default_profiles(colors: list[dict] | None, radius: float) -> dict:
    """The profiles when no file exists yet: purple = the ball in use now, orange = a guess to calibrate."""
    return {"active": "purple", "profiles": {
        "purple": {"colors": _clean_colors(colors), "radius": float(radius), "how": "ball_color.json + field.json"},
        "orange": {"colors": [dict(c) for c in ORANGE_GUESS], "radius": ORANGE_RADIUS_GUESS,
                   "how": "guess: pick the colour on the real ball"}}}


def load_profiles(path: Path, colors: list[dict] | None, radius: float) -> dict:
    """{"active": name, "profiles": {name: {"colors": [...], "radius": m, ...}}}; a missing, unreadable or partial
    file is filled in from default_profiles(colors, radius) (colors / radius: what is in use now)."""
    base = default_profiles(colors, radius)
    try:
        data = json.loads(Path(path).read_text())
        got = data.get("profiles") or {}
    except (OSError, ValueError, AttributeError):
        return base
    # only the names in PROFILES are read; a profile's other keys ("how", ...) are kept, bad colours become [],
    # a radius outside RADIUS_LIMITS falls back to the default
    for name in PROFILES:
        p = got.get(name)
        if not isinstance(p, dict):
            continue
        q = dict(base["profiles"][name])
        q.update({k: v for k, v in p.items() if k not in ("colors", "radius")})
        q["colors"] = _clean_colors(p.get("colors"))
        try:
            r = float(p.get("radius"))
            q["radius"] = r if RADIUS_LIMITS[0] <= r <= RADIUS_LIMITS[1] else base["profiles"][name]["radius"]
        except (TypeError, ValueError):
            pass
        base["profiles"][name] = q
    if data.get("active") in PROFILES:
        base["active"] = data["active"]
    if isinstance(data.get("_note"), str):
        base["_note"] = data["_note"]
    return base


def save_profiles(path: Path, data: dict) -> None:
    """Write ball_profiles.json through a temp file and a rename, so a crash mid-write leaves the old file whole."""
    path = Path(path)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=1) + "\n")
    tmp.replace(path)


OTHER_BALL_DH = 20   # OpenCV hue (0..179): a pick this far from the active ball's hue and nearer another's is that ball


def hue_centre(colors: list[dict]) -> float | None:
    """Circular mean hue (OpenCV 0..179) of the ranges' hues (a range wrapping 179 -> 0 comes as two boxes)."""
    hs = [h for c in colors or [] for h in range(int(c["lo"][0]), int(c["hi"][0]) + 1)]
    if not hs:
        return None
    a = [h * math.pi / 90.0 for h in hs]
    return (math.degrees(math.atan2(sum(map(math.sin, a)), sum(map(math.cos, a)))) / 2.0) % 180.0


def _dh(a: float, b: float) -> float:
    """Distance between two OpenCV hues the short way round the circle (0..90)."""
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def other_ball(colors: list[dict], profiles: dict) -> str | None:
    """The saved ball a picked colour belongs to when it is not the active one (Dec 2 floor: the orange ball was
    played and picked while purple was active, so the purple profile got orange colours and kept purple's radius):
    the pick's hue is more than OTHER_BALL_DH from the active ball's and nearer another profile's. None = fine
    (or the active ball has no colour yet)."""
    h = hue_centre(colors)
    prof = profiles["profiles"]
    mine = hue_centre(prof[profiles["active"]].get("colors"))
    if h is None or mine is None or _dh(h, mine) <= OTHER_BALL_DH:
        return None
    near = [(_dh(h, c), name) for name, p in prof.items()
            if name != profiles["active"] and (c := hue_centre(p.get("colors"))) is not None]
    best = min(near, default=None)
    return best[1] if best and best[0] < _dh(h, mine) else None


def save_field_radius(path: Path, radius: float) -> None:
    """Set "ball_radius" in field.json, keeping every other key (geometry, goal_edit) as it was."""
    path = Path(path)
    data = json.loads(path.read_text())
    data["ball_radius"] = round(float(radius), 4)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    tmp.replace(path)


def set_eye_radius(eye, radius: float) -> None:
    """Apply a new ball radius to a running Eye: the ball's height in the pixel -> floor mapping and the size the
    detector expects (perc.cfg is the Eye's cfg dict; ball_radius_px is recomputed at calibration, scaled here)."""
    cfg = eye.cfg["ball"]
    old = float(cfg["radius"])
    cfg["radius"] = float(radius)
    perc = getattr(eye, "perc", None)
    if perc is not None:
        if perc.cfg is not eye.cfg:
            perc.cfg["ball"]["radius"] = float(radius)
        if getattr(perc, "ball_radius_px", None) and old > 0:
            perc.ball_radius_px = perc.ball_radius_px * float(radius) / old


def _box_overlap(a: dict, b: dict) -> tuple[int, int] | None:
    """Hue interval shared by two HSV boxes (both non-wrapping), or None when they share no colour."""
    lo = [max(x, y) for x, y in zip(a["lo"], b["lo"])]
    hi = [min(x, y) for x, y in zip(a["hi"], b["hi"])]
    return (lo[0], hi[0]) if all(l <= h for l, h in zip(lo, hi)) else None


def overlap_warnings(ball: list[dict], robots: dict[str, list[dict]]) -> list[str]:
    """A warning per robot whose tag-board colour (robot_colors.json) shares colours with the ball's range: the
    ball detector would also see that board (it rejects only patches of the wrong size / without a round outline)."""
    out = []
    for rid, cols in sorted((robots or {}).items()):
        hues = [o for a in ball or [] for b in cols or [] if (o := _box_overlap(a, b))]
        if hues:
            span = ", ".join(f"H {lo}-{hi}" for lo, hi in hues)
            out.append(f"ball colour overlaps the {rid} robot's board colour ({span}): the board can be taken for "
                       f"the ball; pick the colour again on the ball, or recalibrate {rid} (robotcal)")
    return out

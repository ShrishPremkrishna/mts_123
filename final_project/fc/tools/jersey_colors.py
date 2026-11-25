"""Which plate colours are rare in this scene? Scores candidate jersey colours on real frames.

    .venv-fc/bin/python -m fc.tools.jersey_colors fc/runs/*/overhead.mp4      # recorded runs
    .venv-fc/bin/python -m fc.tools.jersey_colors http://127.0.0.1:8800/view.jpg   # live app frame

For each candidate hue family it reports, over the sampled frames, how much of the picture is
already that colour (saturated and bright enough to pass a plate threshold) and the biggest
single blob of it. A plate colour must have (near) zero big blobs: the detector looks for one
plate-sized blob near the robot, so a ball, goal or carpet stripe of that colour competes.
Things on the robot itself (today's blue tag plate, the lime part) show up too; read the
numbers with that in mind. Run it again at the venue: floor and light change the answer.
"""
from __future__ import annotations

import argparse
import sys
import urllib.request

import cv2
import numpy as np

# OpenCV hue (0..179) families. A plate colour gets one family.
FAMILIES = {
    "red": [(0, 7), (173, 179)], "orange": [(8, 19)], "yellow": [(20, 33)], "lime": [(34, 49)],
    "green": [(50, 77)], "cyan": [(78, 97)], "blue": [(98, 124)], "violet": [(125, 144)],
    "magenta": [(145, 172)],
}
S_MIN, V_MIN = 110, 70          # a printed / taped plate is at least this saturated and bright
WIDTH = 1280                    # frames are scored at this width (recordings are 1280 px)


def frames(sources: list[str], per_video: int):
    for s in sources:
        if s.startswith("http"):
            data = urllib.request.urlopen(s, timeout=3).read()
            yield s, cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            continue
        cap = cv2.VideoCapture(s)
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 0
        if n <= 0:
            img = cv2.imread(s)
            if img is not None:
                yield s, img
            continue
        for i in np.linspace(0, n - 1, per_video).astype(int):
            cap.set(cv2.CAP_PROP_POS_FRAMES, int(i))
            ok, img = cap.read()
            if ok:
                yield s, img
        cap.release()


def family_mask(hsv: np.ndarray, ranges) -> np.ndarray:
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        m |= cv2.inRange(hsv, np.array([lo, S_MIN, V_MIN], np.uint8), np.array([hi, 255, 255], np.uint8))
    return m


def score(sources: list[str], per_video: int = 6) -> tuple[dict, int]:
    stats = {k: {"frac": [], "blob": []} for k in FAMILIES}
    n = 0
    for _, img in frames(sources, per_video):
        if img is None:
            continue
        img = cv2.resize(img, (WIDTH, int(img.shape[0] * WIDTH / img.shape[1])), interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        n += 1
        for name, ranges in FAMILIES.items():
            m = family_mask(hsv, ranges)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            k, _, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            stats[name]["frac"].append(float(m.mean() / 255))
            stats[name]["blob"].append(int(st[1:, cv2.CC_STAT_AREA].max()) if k > 1 else 0)
    return stats, n


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sources", nargs="+", help="videos, images or an http frame URL")
    ap.add_argument("--per-video", type=int, default=6, help="frames sampled per video")
    a = ap.parse_args(argv)
    stats, n = score(a.sources, a.per_video)
    if not n:
        sys.exit("no frames read")
    # A plate at the far side of a 1280 px frame is ~12 x 10 cm at ~3 px/cm: ~1000 px. Blobs
    # above 150 px of the same colour (a sixth of that) are worth worrying about.
    print(f"{n} frames at {WIDTH} px; pixels with S>={S_MIN}, V>={V_MIN}")
    print(f"{'colour':8} {'% of picture':>13} {'biggest blob px':>16} {'frames with blob>150px':>23}")
    rows = sorted(stats.items(), key=lambda kv: (np.median(kv[1]["blob"]), np.mean(kv[1]["frac"])))
    for name, s in rows:
        big = sum(b > 150 for b in s["blob"])
        print(f"{name:8} {100 * np.mean(s['frac']):12.3f}% {max(s['blob']):16d} {big:>15d} / {n}")


if __name__ == "__main__":
    main()

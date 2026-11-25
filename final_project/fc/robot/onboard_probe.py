#!/usr/bin/env python3
"""Pi side, EXPERIMENT (not in the control path, no motion): can the front fisheye do the field camera's job?

Answers three physical questions with the real camera on the real Pi:
  1. How far away does it find the ball and an AprilTag (and how big must a tag be)?
  2. What does it cost on the Pi 5 CPU (ms per stage, fps, temperature)?
  3. Does it still see them while the robot trots (motion blur, bobbing)?

Pipeline per frame (NumPy + OpenCV only; both are on the Pi):
  1400x1050 fisheye (IMX296, double-sphere lens of follow_me_pupper/robot/camera_params.yaml)
  -> 3 virtual pinhole views at the horizon (yaw -70/0/+70 deg, 100 x 60 deg each) by one remap
  -> AprilTag 36h11 in each view (OpenCV aruco, as fieldcam) -> solvePnP -> range, bearing, tag facing
  -> ball by HSV colour in the same views -> the blob outline as camera rays -> angular radius rho
     -> range = ball_radius / sin(rho) (no camera height or pitch needed, as Tej's ball_eye).
Positions are in the body frame (x ahead, y left) relative to the camera.

    python3 ~/fc-v1/robot/onboard_probe.py --serve 8091            # live: http://<pi>:8091/
    python3 onboard_probe.py --images 'frames/*.jpg' --ball-hsv ... # offline on saved frames

Opens the sensor with picamera2: only when no camera node runs (one process per sensor).
Prints one JSON line per second; saves raw + annotated frames every --save-every s to --out.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

# Double-sphere lens at 1400x1050 (follow_me_pupper/robot/camera_params.yaml; camera_ros used this size).
LENS = dict(fx=228.81030, fy=228.81030, cx=680.0, cy=479.0, xi=-0.00092, alpha=0.62007)
W, H = 1400, 1050
MAX_ANGLE_DEG = 92.0  # edge of the lit image circle
TILT_UP_DEG = 10.0    # camera optical axis above the body x axis (Tej's mount; matches the Nov 16 frames)
WB_GAINS = (1.4, 3.3)  # fixed white balance from camera_params.yaml (auto WB goes pink indoors)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def project(opt):
    """Optical-frame rays (..., 3) (x right, y down, z ahead) -> fisheye pixels u, v (invalid -> -1)."""
    x, y, z = opt[..., 0], opt[..., 1], opt[..., 2]
    d1 = np.sqrt(x * x + y * y + z * z)
    k = LENS["xi"] * d1 + z
    d2 = np.sqrt(x * x + y * y + k * k)
    den = LENS["alpha"] * d2 + (1 - LENS["alpha"]) * k
    ok = (den > 1e-6) & (z / np.maximum(d1, 1e-12) > math.cos(math.radians(MAX_ANGLE_DEG)))
    den = np.maximum(den, 1e-6)
    u = LENS["fx"] * x / den + LENS["cx"]
    v = LENS["fy"] * y / den + LENS["cy"]
    ok &= (u >= 0) & (u <= W - 1) & (v >= 0) & (v <= H - 1)
    return np.where(ok, u, -1).astype(np.float32), np.where(ok, v, -1).astype(np.float32)


def body_to_optical(d):
    """Body direction(s) (x ahead, y left, z up) -> camera optical frame, camera pitched up TILT_UP_DEG."""
    c = d @ rot_y(math.radians(TILT_UP_DEG)).T  # undo the camera's upward pitch
    return np.stack([-c[..., 1], -c[..., 2], c[..., 0]], axis=-1)


class View:
    """A virtual pinhole camera at body yaw/pitch, sampled from the fisheye by one remap."""

    def __init__(self, name, yaw_deg, pitch_deg, hfov_deg, vfov_deg, scale):
        self.name = name
        self.f = LENS["fx"] * scale
        self.w = int(round(2 * self.f * math.tan(math.radians(hfov_deg) / 2)))
        self.h = int(round(2 * self.f * math.tan(math.radians(vfov_deg) / 2)))
        self.cx, self.cy = (self.w - 1) / 2, (self.h - 1) / 2
        self.K = np.array([[self.f, 0, self.cx], [0, self.f, self.cy], [0, 0, 1.0]])
        self.R = rot_z(math.radians(yaw_deg)) @ rot_y(-math.radians(pitch_deg))  # view-body -> body
        u, v = np.meshgrid(np.arange(self.w, dtype=float), np.arange(self.h, dtype=float))
        d = self.opt_to_body(np.stack([(u - self.cx) / self.f, (v - self.cy) / self.f, np.ones_like(u)], -1))
        mx, my = project(body_to_optical(d))
        self.m1, self.m2 = cv2.convertMaps(mx, my, cv2.CV_16SC2)

    def opt_to_body(self, r):
        """View optical vectors (..., 3) -> body vectors."""
        vb = np.stack([r[..., 2], -r[..., 0], -r[..., 1]], -1)
        return vb @ self.R.T

    def rays(self, pts):
        """Pixels (N, 2) of this view -> unit body rays (N, 3)."""
        pts = np.asarray(pts, float).reshape(-1, 2)
        r = np.stack([(pts[:, 0] - self.cx) / self.f, (pts[:, 1] - self.cy) / self.f, np.ones(len(pts))], -1)
        d = self.opt_to_body(r)
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def remap(self, img):
        return cv2.remap(img, self.m1, self.m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


def make_views(scale):
    return [View("left", 70, -5, 100, 60, scale), View("front", 0, -5, 100, 60, scale),
            View("right", -70, -5, 100, 60, scale)]


class Detector:
    def __init__(self, args):
        self.args = args
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)
        self.hsv = [tuple(int(x) for x in r.split(",")) for r in args.ball_hsv.split(";") if r.strip()]
        s = args.tag_size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        self.k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))

    def tags(self, view, gray):
        corners, ids, _ = self.aruco.detectMarkers(gray)
        out = []
        for c, i in zip(corners or [], [] if ids is None else ids.ravel()):
            c = c.reshape(4, 2)
            ok, rvec, tvec = cv2.solvePnP(self.obj, c, view.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            p = view.opt_to_body(tvec.ravel())
            n = view.opt_to_body(cv2.Rodrigues(rvec)[0][:, 2])  # tag normal (points away from the camera)
            side = float(np.mean(np.linalg.norm(c - np.roll(c, 1, 0), axis=1)))
            out.append(dict(id=int(i), view=view.name, side_px=round(side, 1),
                            range=round(float(np.hypot(p[0], p[1])), 3),
                            bearing_deg=round(math.degrees(math.atan2(p[1], p[0])), 1),
                            facing_deg=round(math.degrees(math.atan2(n[1], n[0])), 1),
                            x=round(float(p[0]), 3), y=round(float(p[1]), 3), corners=c.tolist()))
        return out

    def ball(self, view, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = None
        for hlo, hhi, smin, vmin in self.hsv:
            m = cv2.inRange(hsv, (hlo, smin, vmin), (hhi, 255, 255))
            mask = m if mask is None else mask | m
        mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k_open), cv2.MORPH_CLOSE, self.k_close)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        best = None
        for c in cnts:
            area = cv2.contourArea(c)
            if area < self.args.ball_min_px or len(c) < 8:
                continue
            per = cv2.arcLength(c, True)
            circ = 4 * math.pi * area / (per * per)
            hull = cv2.convexHull(c).reshape(-1, 2)
            rays = view.rays(hull)
            ctr = rays.mean(0)
            ctr /= np.linalg.norm(ctr)
            rho = float(np.median(np.arccos(np.clip(rays @ ctr, -1, 1))))
            if rho < 1e-3:
                continue
            rng = self.args.ball_radius / math.sin(rho)
            p = ctr * rng
            # A floor ball's centre is ball_radius above the floor, i.e. (ball_radius - cam_height) on the camera.
            # The size gives the range; the elevation must agree (Tej's height gate). Kills carpet speckle.
            z_want = self.args.ball_radius - self.args.cam_height
            if rng > self.args.max_range or abs(p[2] - z_want) > 0.04 + 0.05 * rng or circ < self.args.ball_min_circ:
                continue
            if best is None or area > best["area_px"]:
                (bx, by), br = cv2.minEnclosingCircle(c)
                best = dict(view=view.name, area_px=int(area), circ=round(circ, 2), diam_px=round(2 * br, 1),
                            range=round(float(np.hypot(p[0], p[1])), 3),
                            bearing_deg=round(math.degrees(math.atan2(p[1], p[0])), 1),
                            x=round(float(p[0]), 3), y=round(float(p[1]), 3), z=round(float(p[2]), 3),
                            px=[round(bx, 1), round(by, 1), round(br, 1)])
        return best, mask


def temp_c():
    try:
        return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except Exception:
        return None


class PiCam:
    def __init__(self, args):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(main={"format": "RGB888", "size": (W, H)}, buffer_count=4)
        self.cam.configure(cfg)
        ctl = {"AwbEnable": False, "ColourGains": WB_GAINS}
        if args.exposure_us:
            ctl.update(AeEnable=False, ExposureTime=int(args.exposure_us), AnalogueGain=float(args.gain))
        self.cam.set_controls(ctl)
        self.cam.start()

    def read(self):
        return self.cam.capture_array("main")  # picamera2 "RGB888" is BGR-ordered

    def close(self):
        self.cam.stop()
        self.cam.close()


class Images:
    def __init__(self, pattern, loop):
        self.files = sorted(glob.glob(os.path.expanduser(pattern)))
        if not self.files:
            raise SystemExit(f"no images match {pattern}")
        self.i, self.loop, self.names = 0, loop, []

    def read(self):
        if self.i >= len(self.files):
            if not self.loop:
                return None
            self.i = 0
        f = self.files[self.i]
        self.i += 1
        img = cv2.imread(f)
        if img.shape[1] != W:
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
        self.names.append(f)
        return img

    def close(self):
        pass


def annotate(views, imgs, tags, ball):
    tiles = []
    for v, im in zip(views, imgs):
        im = im.copy()
        for t in tags:
            if t["view"] == v.name:
                c = np.array(t["corners"], np.int32)
                cv2.polylines(im, [c], True, (0, 255, 0), 2)
                cv2.putText(im, f"{t['id']} {t['range']:.2f}m {t['bearing_deg']:+.0f}", tuple(c[0]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        if ball and ball["view"] == v.name:
            bx, by, br = ball["px"]
            cv2.circle(im, (int(bx), int(by)), int(br), (255, 0, 255), 2)
            cv2.putText(im, f"ball {ball['range']:.2f}m {ball['bearing_deg']:+.0f}", (int(bx - br), int(by - br - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
        cv2.putText(im, v.name, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        tiles.append(im)
    return np.hstack(tiles)


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg, self.status = None, {}


def serve(port, shared):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            with shared.lock:
                jpeg, status = shared.jpeg, shared.status
            if self.path.startswith("/frame.jpg") and jpeg:
                body, ctype = jpeg, "image/jpeg"
            elif self.path.startswith("/status"):
                body, ctype = json.dumps(status).encode(), "application/json"
            else:
                body = (b"<html><body style='background:#111;color:#ddd;font-family:monospace'>"
                        b"<img id=i style='width:100%'><pre id=s></pre><script>"
                        b"setInterval(()=>{i.src='/frame.jpg?'+Date.now();"
                        b"fetch('/status').then(r=>r.json()).then(j=>s.textContent=JSON.stringify(j,null,1))},300)"
                        b"</script></body></html>")
                ctype = "text/html"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--images", help="glob of saved fisheye frames instead of the camera")
    ap.add_argument("--loop", action="store_true", help="repeat --images (for timing)")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl-C)")
    ap.add_argument("--threads", type=int, default=2, help="OpenCV threads (bounds the CPU this takes)")
    ap.add_argument("--scale", type=float, default=1.5, help="view pixels per fisheye centre pixel (small tags: 2)")
    ap.add_argument("--tag-size", type=float, default=0.15, help="black-square side of the test tag, m")
    ap.add_argument("--ball-radius", type=float, default=0.089)
    ap.add_argument("--ball-hsv", default="125,165,60,40",
                    help="hmin,hmax,smin,vmin[;...] OpenCV HSV (purple default; tune from saved frames)")
    ap.add_argument("--ball-min-px", type=int, default=60)
    ap.add_argument("--max-range", type=float, default=4.0, help="ignore balls farther than this, m (field diagonal ~3.5)")
    ap.add_argument("--cam-height", type=float, default=0.16, help="camera above the floor, m (height gate)")
    ap.add_argument("--ball-min-circ", type=float, default=0.45)
    ap.add_argument("--exposure-us", type=int, default=0, help="fixed exposure (blur test), 0 = auto")
    ap.add_argument("--gain", type=float, default=4.0, help="analogue gain with --exposure-us")
    ap.add_argument("--no-tags", action="store_true")
    ap.add_argument("--no-ball", action="store_true")
    ap.add_argument("--serve", type=int, default=0, help="HTTP port for a live annotated view")
    ap.add_argument("--save-every", type=float, default=2.0, help="save raw+annotated every N s (0 = never)")
    ap.add_argument("--out", default="~/fc-v1/onboard_probe")
    args = ap.parse_args()

    cv2.setNumThreads(args.threads)
    t0 = time.time()
    out = Path(os.path.expanduser(args.out)) / time.strftime("%Y%m%dT%H%M%S")
    if args.save_every:
        out.mkdir(parents=True, exist_ok=True)
    views = make_views(args.scale)
    det = Detector(args)
    src = Images(args.images, args.loop) if args.images else PiCam(args)
    shared = Shared()
    if args.serve:
        serve(args.serve, shared)
    stages = {k: [] for k in ("grab", "remap", "tags", "ball", "total")}
    n, last_print, last_save, last = 0, time.monotonic(), 0.0, {}
    print(json.dumps({"event": "start", "views": [(v.name, v.w, v.h) for v in views], "out": str(out),
                      "args": vars(args)}), flush=True)
    try:
        while True:
            ta = time.perf_counter()
            img = src.read()
            if img is None:
                break
            tb = time.perf_counter()
            vimgs = [v.remap(img) for v in views]
            tc = time.perf_counter()
            tags = []
            if not args.no_tags:
                for v, im in zip(views, vimgs):
                    tags += det.tags(v, cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
                best = {}
                for t in tags:  # a tag in two overlapping views: keep the bigger (more central) sighting
                    if t["id"] not in best or t["side_px"] > best[t["id"]]["side_px"]:
                        best[t["id"]] = t
                tags = list(best.values())
            td = time.perf_counter()
            ball = None
            if not args.no_ball:
                for v, im in zip(views, vimgs):
                    b, _ = det.ball(v, im)
                    if b and (ball is None or b["area_px"] > ball["area_px"]):
                        ball = b
            te = time.perf_counter()
            for k, a, b in (("grab", ta, tb), ("remap", tb, tc), ("tags", tc, td), ("ball", td, te), ("total", ta, te)):
                stages[k].append((b - a) * 1000)
            n += 1
            last = dict(tags=[{k: v for k, v in t.items() if k != "corners"} for t in tags], ball=ball)
            now = time.monotonic()
            want_jpeg = args.serve or (args.save_every and now - last_save >= args.save_every) or args.images
            if want_jpeg:
                mosaic = annotate(views, vimgs, tags, ball)
                if args.serve:
                    ok, buf = cv2.imencode(".jpg", mosaic, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    with shared.lock:
                        shared.jpeg = buf.tobytes()
                if args.save_every and (now - last_save >= args.save_every or args.images):
                    last_save = now
                    cv2.imwrite(str(out / f"{n:05d}_raw.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                    cv2.imwrite(str(out / f"{n:05d}_views.jpg"), mosaic, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if args.images and not args.loop:
                print(json.dumps({"frame": src.names[-1], **last}), flush=True)
            if now - last_print >= 1.0:
                dt = now - last_print
                rep = {"t": round(time.time() - t0, 1), "fps": round(len(stages["total"]) / dt, 1),
                       "ms_mean": {k: round(float(np.mean(v)), 1) for k, v in stages.items() if v},
                       "ms_p95": {k: round(float(np.percentile(v, 95)), 1) for k, v in stages.items() if v},
                       "temp_c": temp_c(), "load": os.getloadavg()[0], **last}
                print(json.dumps(rep), flush=True)
                with shared.lock:
                    shared.status = rep
                stages = {k: [] for k in stages}
                last_print = now
            if args.seconds and time.time() - t0 >= args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()


if __name__ == "__main__":
    main()

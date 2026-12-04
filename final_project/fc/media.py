"""Side threads for pictures: onboard camera feeds (MJPEG in) and run recording (MP4 out).

Neither ever takes the app lock or blocks the control loop: each owns a daemon thread and the
loop / HTTP handlers only read the latest result.

- CamFeed(url): reads a robot's MJPEG stream (fc/robot/camstream.py), keeps the newest JPEG.
  Frames are cut on JPEG start/end markers, so any multipart boundary works. Stdlib only.
- Recorder(path, grab): writes the overhead camera to an MP4 at a fixed rate. `grab()` returns
  (BGR frame, frame number); the latest frame is repeated when the camera is slower, so video
  time stays real time. Needs OpenCV (only used with the camera source).
  The file survives the app dying mid-run (Nov 30: an app restart mid-match left overhead.mp4 without
  its moov atom, unplayable). With ffmpeg on PATH (brew install ffmpeg) it is a FRAGMENTED MP4 written by
  an ffmpeg child in its own session: a fragment per second is complete on disk, and when the app exits
  in any way (Ctrl-C, kill -9, os.execv restart) the pipe closes and ffmpeg finishes the file itself.
  Without ffmpeg it falls back to OpenCV's mp4v writer, which is playable only once close() ran
  (App.close() finishes the run on Ctrl-C / SIGTERM / restart; a kill -9 still loses that file).

Used by app.py: one CamFeed per real robot with a cam_url (GET /cam/<robot>.jpg serves latest(), /state shows
status()); one Recorder per run while the `record` param is on (camera source), writing <run>/overhead.mp4 from
Eye.frame at `rec_fps`. No locks here: only the owning thread writes its attributes (jpeg, t, fps, frames, error) and
the readers take them as they are. Times are time.monotonic() seconds.
"""
from __future__ import annotations

import shutil
import subprocess
import threading
import time
import urllib.request

SOI, EOI = b"\xff\xd8", b"\xff\xd9"     # JPEG start-of-image / end-of-image markers


class CamFeed:
    """Newest JPEG of one MJPEG-over-HTTP stream, read by its own daemon thread (started here, never joined).

    The thread reconnects for ever, retry_s after every error or end of stream; timeout_s is the urlopen timeout
    (connect and each read), so a silent stream also ends in a reconnect. A frame older than stale_s is not served:
    latest() returns None and status()["ok"] is False, with the last connection error (or "stalled") as the reason.
    """

    def __init__(self, url: str, stale_s: float = 2.0, retry_s: float = 2.0, timeout_s: float = 3.0):
        self.url, self.stale_s, self.retry_s, self.timeout_s = url, stale_s, retry_s, timeout_s
        self.jpeg: bytes | None = None
        self.t = 0.0                 # monotonic time of the newest frame
        self.frames = 0
        self.fps = 0.0               # smoothed frame rate of the stream (see _read)
        self.error = "connecting"    # None while a connection is open; else why there is none
        self._stop = False
        threading.Thread(target=self._run, daemon=True, name="fc-camfeed").start()

    def status(self) -> dict:
        """{ok, age, fps, frames, error} for the UI: ok = a frame younger than stale_s; age (s) is None before the
        first frame; error is None when ok, else the last connection error or "stalled"."""
        age = time.monotonic() - self.t if self.t else None
        ok = age is not None and age < self.stale_s
        return {"ok": ok, "age": None if age is None else round(age, 2), "fps": round(self.fps, 1),
                "frames": self.frames, "error": None if ok else (self.error or "stalled")}

    def latest(self) -> bytes | None:
        """The newest JPEG, or None when there is none younger than stale_s (a frozen picture is never served)."""
        return self.jpeg if self.status()["ok"] else None

    def close(self) -> None:
        """Ask the thread to end; returns at once (the thread sees it at its next read or after its retry sleep)."""
        self._stop = True

    def _run(self) -> None:
        """Thread body: connect, read until the stream ends or fails, note why, sleep retry_s, again."""
        while not self._stop:
            try:
                with urllib.request.urlopen(self.url, timeout=self.timeout_s) as r:
                    self.error = None
                    self._read(r)
                self.error = "stream ended"
            except Exception as e:  # noqa: BLE001 - keep retrying; the UI shows why
                self.error = f"{type(e).__name__}: {e}"[:120]
            time.sleep(self.retry_s)

    def _read(self, r) -> None:
        """Cut complete JPEGs (SOI..EOI) out of the byte stream r and keep the newest; returns when the stream ends.
        fps is an exponential average (0.8 old + 0.2 new) of 1 / the gap between frames. Read errors go to _run."""
        buf, prev = b"", None
        while not self._stop:
            chunk = r.read1(65536) if hasattr(r, "read1") else r.read(16384)
            if not chunk:
                return
            buf += chunk
            while True:
                a = buf.find(SOI)
                b = buf.find(EOI, a + 2) if a >= 0 else -1
                if a < 0 or b < 0:
                    break
                self.jpeg, buf = buf[a:b + 2], buf[b + 2:]
                now = time.monotonic()
                if prev is not None:
                    self.fps = 0.8 * self.fps + 0.2 / max(now - prev, 1e-3)
                prev, self.t = now, now
                self.frames += 1
            if len(buf) > 4_000_000:     # garbage without markers: drop it
                buf = b""


def _ffmpeg_codec(ffmpeg: str) -> list[str]:
    """H.264 when this ffmpeg has libx264 (small, plays everywhere), else its built-in MPEG-4 part 2."""
    try:
        enc = subprocess.run([ffmpeg, "-hide_banner", "-encoders"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        enc = ""
    if " libx264 " in enc:
        return ["-c:v", "libx264", "-preset", "veryfast", "-crf", "26", "-pix_fmt", "yuv420p"]
    return ["-c:v", "mpeg4", "-q:v", "5", "-pix_fmt", "yuv420p"]


class _FfmpegWriter:
    """cv2.VideoWriter look-alike: raw BGR frames into an ffmpeg child that writes a fragmented MP4 (one
    keyframe + fragment per second). start_new_session: Ctrl-C in the app's terminal does not reach it; it
    ends when its stdin closes (release(), or the app process dying), and finishes the file then."""

    def __init__(self, ffmpeg: str, path: str, fps: float, size: tuple[int, int]):
        """Start the ffmpeg child. size = (width, height) of the frames write() will send (px)."""
        w, h = size
        g = max(1, round(fps))      # frames per keyframe = one second: with frag_keyframe, one fragment per second
        # pad: yuv420p needs even width and height. empty_moov: the header is written first, so the file plays
        # however it ends. -y: overwrite. stderr is kept only for the error text in write()
        cmd = [ffmpeg, "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24",
               "-s", f"{w}x{h}", "-r", f"{fps:g}", "-i", "-", "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2",
               *_ffmpeg_codec(ffmpeg), "-g", str(g), "-keyint_min", str(g),
               "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-f", "mp4", path]
        self.size = size
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                  start_new_session=True)

    def isOpened(self) -> bool:  # noqa: N802 - cv2 name
        """True while the ffmpeg child is alive."""
        return self.p.poll() is None

    def write(self, frame) -> None:
        """One BGR frame into ffmpeg's stdin (resized first if it is not the size given at start). Raises RuntimeError
        when the pipe is closed, with the end of ffmpeg's stderr if it has exited."""
        if (frame.shape[1], frame.shape[0]) != self.size:
            import cv2
            frame = cv2.resize(frame, self.size)
        try:
            self.p.stdin.write(frame.tobytes())
        except (BrokenPipeError, ValueError, OSError):
            err = (self.p.stderr.read() or b"").decode(errors="replace").strip() if self.p.poll() is not None else ""
            raise RuntimeError(f"ffmpeg stopped: {err[-200:] or 'pipe closed'}") from None

    def release(self) -> None:
        """Close stdin (ffmpeg then finishes the file) and wait for it, at most 20 s; after that it is killed."""
        try:
            self.p.stdin.close()
        except OSError:
            pass
        try:
            self.p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            self.p.kill()


class Recorder:
    """Writes grab()'s latest frame to an MP4 at a fixed rate on its own daemon thread (started here).

    grab() -> (BGR frame or None, frame number); it is called from the recorder thread, so it must be thread-safe
    (Eye.frame takes the eye's lock). Frames wider than `width` px are scaled down. After the run: `frames` =
    frames written (repeats included), `kind` = "fragmented-mp4" (ffmpeg) or "mp4v" (OpenCV), `error` = None or why
    recording stopped (no OpenCV, the writer did not open, any exception in the thread). It never raises into the app.
    """

    def __init__(self, path, grab, fps: float = 15.0, width: int = 1280, ffmpeg: str | None | bool = True):
        self.path, self.grab, self.fps, self.width = str(path), grab, float(fps), int(width)
        # ffmpeg=True: from PATH (fragmented MP4, survives a crash); False/None: OpenCV only
        self.ffmpeg = shutil.which("ffmpeg") if ffmpeg is True else (ffmpeg or None)
        self.kind = "fragmented-mp4" if self.ffmpeg else "mp4v"
        self.frames = 0
        self.error: str | None = None
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True, name="fc-recorder")
        self.thread.start()

    def stop(self) -> None:
        """Ask the thread to finish the file; returns at once."""
        self._stop = True

    def close(self, timeout: float = 10.0) -> None:
        """Finish the file and wait for it (app exit)."""
        self._stop = True
        self.thread.join(timeout)

    def _open(self, cv2, size):
        """The writer for frames of size (width, height): the ffmpeg child when there is one, else OpenCV's mp4v."""
        if self.ffmpeg:
            return _FfmpegWriter(self.ffmpeg, self.path, self.fps, size)
        return cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, size)

    def _run(self) -> None:
        """Thread body: every 1 / fps s take the latest frame and write it; the file is finished (writer.release())
        when stop() / close() is called or anything fails. The writer opens at the first frame, with that frame's
        (scaled) size; until then nothing is written."""
        try:
            import cv2
        except ImportError as e:
            self.error = f"no OpenCV: {e}"
            return
        writer, last, dt = None, None, 1.0 / self.fps
        nxt = time.monotonic()      # when the next video frame is due
        try:
            while not self._stop:
                frame, _n = self.grab()
                if frame is not None:
                    h, w = frame.shape[:2]
                    if w > self.width:
                        # height rounded down to an even number (yuv420p video needs even sizes)
                        frame = cv2.resize(frame, (self.width, int(h * self.width / w) // 2 * 2),
                                           interpolation=cv2.INTER_AREA)
                    last = frame
                if last is not None:
                    if writer is None:
                        writer = self._open(cv2, (last.shape[1], last.shape[0]))
                        if not writer.isOpened():
                            self.error, writer = f"{self.kind} writer did not open", None
                            return
                    # one write per tick missed so far (capped): video time stays real time
                    now = time.monotonic()
                    nxt = max(nxt, now - 1.0)      # a slow disk drops time rather than piling up
                    n = max(1, min(5, int((now - nxt) / dt) + 1))
                    for _ in range(n):
                        writer.write(last)
                    self.frames += n
                    nxt += n * dt
                else:
                    nxt += dt
                time.sleep(max(0.0, nxt - time.monotonic()))
        except Exception as e:  # noqa: BLE001 - recording must never take the app down
            self.error = f"{type(e).__name__}: {e}"
        finally:
            if writer is not None:
                writer.release()

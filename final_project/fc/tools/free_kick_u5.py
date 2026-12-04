#!/usr/bin/env python3
"""Free kick with the proven u5 leg kick (Dec 3, 2026).

The kicker (blue, host mts) runs Tej's u5 kick release: its tool server on the Pi (port 18090) plays
kick_in_place = the leg-kick policy 9c841f26 with the fast walk-kick-walk transition (robot-tested Nov 19).
The goalie (red) keeps goal in the Pupper FC app: goalie test, red only. FC classifies each shot from the camera
(ShotCounter): conceded = GOAL, the kicker gets the first ball; saved, missed or no shot on target = the goalie
gets the first ball.

This runner: opens an ssh tunnel to the kicker's tool server, checks both sides, waits for the operator, counts
3-2-1, plays kick_in_place, and prints and says the result. Python standard library only.

    python3 free_kick_u5.py                 # right paw, kicker blue on host mts, goalie red, FC at 127.0.0.1:8800
    python3 free_kick_u5.py --side left --quiet

Stops: Ctrl-C sends stop to the kicker. R3 on the kicker's DualSense latches its native e-stop. Space / Esc on the
FC screen stop the goalie.
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request

# Layout (the module docstring above is the --help text, so the map is here): http() is the one JSON-over-HTTP
# helper; Kicker talks to the u5 tool server through the ssh tunnel; Field only reads the FC app's /state (this
# script sends the app and the goalie nothing); one_kick is one countdown / kick / judge cycle; main repeats it per
# Enter. Child processes: `ssh -N -L` (the tunnel, terminated on exit) and macOS `say`. Each Enter starts robot
# motion (kick_in_place on the kicker). Times in seconds.
TOOL_PORT = 18090        # the u5 tool server on the Pi (localhost only there)
JUDGE_S = 10.0           # after the kick request: no shot record by then = no shot on target
SETTLE_S = 1.6           # after a shot record: a "saved" can still turn into "conceded" (ShotCounter GRACE_S 1.5)
JOB_S = 30.0             # kick_in_place must end within this (it takes ~4 s)
PAW = {"right": "4.6 cm right of the midline", "left": "4.0 cm left of the midline"}


class Abort(Exception):
    """A reason to end the session: main prints it, sends stop to the kicker and exits 1."""
    pass


def http(method: str, url: str, body: dict | None = None, headers: dict | None = None, timeout: float = 5.0) -> dict:
    """One JSON request; the reply as a dict. An HTTP error status gives the error body's JSON, or {"success": False,
    "message": "HTTP <code>"} when that is not JSON. No connection / timeout: raises (an OSError)."""
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json", **(headers or {})})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        try:
            return json.loads(e.read() or b"{}")
        except ValueError:
            return {"success": False, "message": f"HTTP {e.code}"}


class Kicker:
    """Client of the u5 tool server (the same calls as overhead_kick.py Robot, robot-tested Nov 20)."""

    def __init__(self, url: str):
        self.url = url.rstrip("/")

    def health(self) -> dict:
        """GET /health (the reply carries command_epoch, which start() sends back)."""
        return http("GET", self.url + "/health")

    def status(self) -> dict:
        """robot_status's details ({} if none): current_action, queued, last_outcome."""
        return (http("POST", self.url + "/tools/robot_status", {}) or {}).get("details") or {}

    def start(self, tool: str, args: dict) -> str | None:
        """Submit a tool call with the server's current command epoch in the X-Pupper-Command-Epoch header. Returns
        the job id (None if the reply names none); raises Abort when the server refuses."""
        epoch = self.health().get("command_epoch") or ""
        res = http("POST", self.url + "/tools/" + tool, args, {"X-Pupper-Command-Epoch": epoch}, timeout=30.0)
        if not res.get("success"):
            raise Abort(f"{tool} refused: {res.get('message')}")
        return ((res.get("details") or {}).get("submission") or {}).get("job_id")

    def outcome(self, job: str | None) -> dict | None:
        """The job's last_outcome once the queue is idle and it is recorded, else None."""
        st = self.status()
        if st.get("current_action") is not None or st.get("queued"):
            return None
        last = st.get("last_outcome") or {}
        return last if (not job or last.get("job_id") == job) else None

    def stop(self) -> None:
        """POST /tools/stop to the kicker; every error is swallowed (it runs on the way out)."""
        try:
            http("POST", self.url + "/tools/stop", {}, timeout=3.0)
        except Exception:  # noqa: BLE001 - stop must not raise
            pass


class Field:
    """The Pupper FC app (goalie test) over HTTP."""

    def __init__(self, url: str):
        self.url = url.rstrip("/")

    def state(self) -> dict:
        """GET /state of the FC app."""
        return http("GET", self.url + "/state")

    @staticmethod
    def counts(st: dict) -> dict:
        """The running test's shot counters from a /state reply (a missing one counts as 0)."""
        t = st.get("test") or {}
        return {k: int(t.get(k) or 0) for k in ("conceded", "saved", "missed", "unclear", "shots")}


def verdict(c0: dict, c1: dict) -> str | None:
    """goal | saved | missed | unclear from the change in FC's shot counts, or None (no new shot)."""
    d = {k: c1[k] - c0[k] for k in c0}
    for k, word in (("conceded", "goal"), ("saved", "saved"), ("missed", "missed"), ("unclear", "unclear")):
        if d[k] > 0:
            return word
    return None


def result_line(word: str | None, kicker: str, goalie: str) -> str:
    """The announced result for a verdict() word; anything but a goal gives the goalie the first ball."""
    K, G = kicker.upper(), goalie.upper()
    return {"goal": f"GOAL! {K} gets the first ball",
            "saved": f"SAVED by {G}! {G} gets the first ball",
            "missed": f"NO GOAL (wide). {G} gets the first ball",
            "unclear": f"NO GOAL (ball not seen). {G} gets the first ball",
            None: f"NO GOAL (no shot on target). {G} gets the first ball"}[word]


def say(text: str, quiet: bool) -> None:
    """Speak text with the `say` command without waiting for it; nothing when quiet or where `say` is missing."""
    if not quiet and shutil.which("say"):
        subprocess.Popen(["say", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def open_tunnel(host: str, port: int) -> subprocess.Popen | None:
    """ssh -L port -> the Pi's tool server; reuse one that already answers. Returns the process to close, or None."""
    k = Kicker(f"http://127.0.0.1:{port}")
    try:
        if k.health():
            return None
    except OSError:
        pass
    p = subprocess.Popen(["ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes",
                          "-o", "ServerAliveInterval=5", "-L", f"{port}:127.0.0.1:{TOOL_PORT}", host])
    for _ in range(50):
        time.sleep(0.2)
        if p.poll() is not None:
            raise Abort(f"ssh tunnel to {host} ended (exit {p.returncode}): is the host up?")
        try:
            if k.health():
                return p
        except OSError:
            continue
    p.terminate()
    raise Abort(f"no tool server on {host}:{TOOL_PORT}: start the u5 API (kickfree session start-api)")


def preflight(kicker: Kicker, field: Field, goalie: str) -> None:
    """Abort when the kicker is busy or no FC app answers; otherwise wait, re-checking on each Enter, until the app
    is running the goalie test for `goalie`."""
    st = kicker.status()
    if st.get("current_action") is not None or st.get("queued"):
        raise Abort(f"the kicker is busy: {st.get('current_action')}")
    print(f"kicker: tool server up, idle; last: {(st.get('last_outcome') or {}).get('message', '-')}")
    while True:
        try:
            s = field.state()
        except OSError as e:
            raise Abort(f"no Pupper FC app at {field.url}: start it (fc/run.sh camera --robots {goalie})") from e
        t = s.get("test") or {}
        if t.get("name") == "goalie" and t.get("robot") == goalie:
            print(f"goalie: FC goalie test running for {goalie} ({t.get('time_left')} s left), "
                  f"shots so far {Field.counts(s)}")
            return
        input(f"goalie: no FC goalie test for {goalie} yet. Start it:\n"
              f"  python -m fc.ctl test goalie robot={goalie} seconds=900\nthen press Enter ")


def one_kick(kicker: Kicker, field: Field, side: str, names: tuple[str, str], quiet: bool) -> str | None:
    """Count down, start kick_in_place, then watch both sides. Returns goal / saved / missed / unclear, None (no new
    shot record within JUDGE_S of the request) or "failed" (the kick job ended unsuccessfully before any shot
    record). The verdict is read SETTLE_S after the first new shot record; the loop also waits for the job's outcome,
    at most JOB_S."""
    kname, gname = names
    c0 = Field.counts(field.state())
    for n in ("3", "2", "1"):
        print(f"   {n}", flush=True)
        say(n, quiet)
        time.sleep(1.0)
    t_req = time.monotonic()
    job = kicker.start("kick_in_place", {"side": side})
    print(f"KICK ({side} paw, job {job})", flush=True)
    word, t_rec, out = None, None, None
    while True:
        now = time.monotonic()
        if out is None:
            out = kicker.outcome(job)
            if out is not None:
                print(f"kicker: {'ok' if out.get('success') else 'FAILED'} after {now - t_req:.1f} s: {out.get('message')}")
                if not out.get("success") and word is None:
                    return "failed"
        w = verdict(c0, Field.counts(field.state()))
        if w is not None and t_rec is None:
            t_rec = now
        word = w if w is not None else word
        done_judging = (t_rec is not None and now - t_rec >= SETTLE_S) or (t_rec is None and now - t_req >= JUDGE_S)
        if done_judging and (out is not None or now - t_req >= JOB_S):
            break
        time.sleep(0.1)
    if out is None:
        print("kicker: the kick job did not report its end: check robot_status / R3")
    return word


def main() -> int:
    """Tunnel, preflight, then one kick per Enter until q. Returns 0 (q), 1 (Abort) or 130 (Ctrl-C); the last two
    send stop to the kicker first. A tunnel this run opened is closed on the way out."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--side", choices=("right", "left"), default="right", help="kicking paw (default right)")
    ap.add_argument("--host", default="mts", help="kicker ssh host (default mts = blue)")
    ap.add_argument("--kicker", default="blue")
    ap.add_argument("--goalie", default="red")
    ap.add_argument("--fc", default="http://127.0.0.1:8800", help="Pupper FC app URL")
    ap.add_argument("--port", type=int, default=18190, help="local port of the ssh tunnel")
    ap.add_argument("--quiet", action="store_true", help="no spoken countdown / result")
    a = ap.parse_args()
    tunnel = None
    kicker = Kicker(f"http://127.0.0.1:{a.port}")
    field = Field(a.fc)
    try:
        tunnel = open_tunnel(a.host, a.port)
        preflight(kicker, field, a.goalie)
        while True:
            cmd = input(f"\nBall at {a.kicker.upper()}'s {a.side} paw (centre ~25 cm ahead of the body centre, "
                        f"{PAW[a.side]}), area clear? Enter = kick, q = quit: ").strip().lower()
            if cmd == "q":
                return 0
            word = one_kick(kicker, field, a.side, (a.kicker, a.goalie), a.quiet)
            if word == "failed":
                line = "KICK FAILED: no result. Check the kicker, then try again"
            else:
                line = result_line(word, a.kicker, a.goalie)
            print("\n=== FREE KICK: " + line + " ===")
            say(line.split(".")[0].replace("!", ""), a.quiet)
    except KeyboardInterrupt:
        print("\nstop: sending stop to the kicker")
        kicker.stop()
        return 130
    except Abort as e:
        print(f"ABORT: {e}", file=sys.stderr)
        kicker.stop()
        return 1
    finally:
        if tunnel is not None:
            tunnel.terminate()


if __name__ == "__main__":
    sys.exit(main())

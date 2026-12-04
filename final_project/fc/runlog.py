"""Per-run log folder: params.json, events.jsonl (compact, loop rate), summary.json.

Writes go through a queue to one writer thread, so the control loop never waits on disk.
Stdlib only.

Entry points (all used by app.py): RunLog (one per test / match run, made when the run starts), Metrics (ticked from
the control loop, summarised into summary.json's "metrics") and list_runs (GET /runs, read by `fc.ctl last`).
Run folders live in fc/runs/ (gitignored). Times are time.monotonic() seconds; poses are field frame, SI units.
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

RUNS = Path(__file__).parent / "runs"


def _r(v, nd=3):
    """Round floats recursively so events.jsonl stays small."""
    if isinstance(v, float):
        return round(v, nd)
    if isinstance(v, dict):
        return {k: _r(x, nd) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_r(x, nd) for x in v]
    return v


class RunLog:
    """One run folder `<root>/<UTC stamp>-<test>` and its writer thread.

    Threads: event() (the control loop every tick, plus the app's event messages) only puts on a bounded queue; a
    full queue drops the record and counts it in `dropped`. The daemon thread `runlog-<test>` is the only one that
    touches events.jsonl. The file is block-buffered (64 KiB), so the newest records are on disk only after finish().
    The app calls finish() from a side thread when the run ends; it stops the writer and writes summary.json."""

    def __init__(self, test: str, params: dict, meta: dict | None = None, root: Path = RUNS):
        """Create the folder (a second run in the same second gets `-2`, `-3`, ...), write params.json =
        {"params": params, **meta} and start the writer thread."""
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.dir = root / f"{stamp}-{test}"
        n = 1
        while self.dir.exists():
            n += 1
            self.dir = root / f"{stamp}-{test}-{n}"
        self.dir.mkdir(parents=True)
        self.test, self.t0 = test, time.monotonic()
        self.n_events = 0
        self._q: queue.Queue = queue.Queue(maxsize=20000)   # ~11 min of 30 Hz records if the disk stalls
        self.dropped = 0
        (self.dir / "params.json").write_text(json.dumps({"params": params, **(meta or {})}, indent=1))
        self._f = open(self.dir / "events.jsonl", "a", buffering=1 << 16)
        self._thread = threading.Thread(target=self._writer, daemon=True, name=f"runlog-{test}")
        self._thread.start()
        self.closed = False

    def event(self, rec: dict) -> None:
        """Queue one record (never blocks). `dt` = seconds since run start is added."""
        if self.closed:
            return
        rec = {"dt": round(time.monotonic() - self.t0, 3), **rec}
        try:
            self._q.put_nowait(rec)
            self.n_events += 1
        except queue.Full:
            self.dropped += 1

    def _writer(self) -> None:
        """Writer thread body: one compact JSON line per queued record until the None that finish() queues, then
        flush and close. A record json cannot encode becomes a {"log_error": ...} line; the thread keeps going."""
        while True:
            rec = self._q.get()
            if rec is None:
                break
            try:
                self._f.write(json.dumps(_r(rec), separators=(",", ":")) + "\n")
            except (TypeError, ValueError) as e:
                self._f.write(json.dumps({"log_error": str(e)}) + "\n")
        self._f.flush()
        self._f.close()

    def finish(self, summary: dict) -> dict:
        """Flush events and write summary.json. Called off the control loop."""
        if self.closed:
            return summary
        self.closed = True   # event() ignores everything from here on
        summary = {"test": self.test, "duration_s": round(time.monotonic() - self.t0, 2),
                   "events": self.n_events, "dropped": self.dropped, **summary}
        self._q.put(None)               # after every record already queued: the writer drains them first
        self._thread.join(timeout=5)    # a stuck disk does not hold summary.json back for more than 5 s
        (self.dir / "summary.json").write_text(json.dumps(_r(summary), indent=1))
        return summary


def list_runs(root: Path = RUNS, limit: int = 30) -> list[dict]:
    """The newest `limit` run folders, newest first (names start with the UTC stamp, so name order is time order):
    [{"name", "summary"}], summary None while the run has no summary.json yet or it does not parse."""
    if not root.exists():
        return []
    out = []
    for d in sorted((p for p in root.iterdir() if p.is_dir()), reverse=True)[:limit]:
        s = d / "summary.json"
        summary = None
        if s.exists():
            try:
                summary = json.loads(s.read_text())
            except ValueError:
                pass
        out.append({"name": d.name, "summary": summary})
    return out


LEVELS = ("ok", "warn", "bad")
# Forward/back chatter. A vx reversal = |vx| >= VX_MIN one way, then >= VX_MIN the other way within VX_GAP_S
# (a pass through zero, not a stop-then-go: the camera + walker loop is ~0.3-0.6 s, so a longer pause is a
# deliberate stop). VX_MIN is the spin_frac cut: below it the walker barely steps. "Useless" = the command
# flipped back before the camera saw the robot's forward speed (pose change along its heading over >= FWD_DT_S)
# reach FWD_MIN the new way: the robot never followed.
VX_MIN, VX_GAP_S, FWD_MIN, FWD_DT_S = 0.05, 0.5, 0.03, 0.15
TILT_DEG, TILT_ACK_AGE_S = 20.0, 0.5   # tilt from the bridge ack (imu.tilt_deg), only while the ack is fresh


def _num(v) -> bool:
    """A finite real number (bool excluded): ack fields can be missing, null or NaN."""
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


class Metrics:
    """Per-run numbers every summary.json carries, accumulated at loop rate (cheap, no disk).

    Per robot: seen fraction, path length (overhead camera), stale stops, wz reversals and fast
    ones (< 1 s after the previous), spin fraction (|wz| > 0.8 with |vx| < 0.05), worst IMU
    level, packets sent/acked, loss, RTT p95, final pose. Plus run time and loop overruns.
    Moving time (commanded |vx| or |vy| >= VX_MIN or |wz| >= 0.1): vx reversals per moving minute
    and the share the robot never followed (see VX_MIN); share of it with ack tilt > TILT_DEG; max tilt."""

    def __init__(self, robots: list[str], t0: float, overruns0: int = 0, link0: dict | None = None):
        """`t0` = run start (time.monotonic()). `overruns0` and `link0` (link.status() at the start) are baselines:
        the loop-overrun and per-robot sent / acks counters keep counting across runs, summary() reports the
        difference."""
        self.t0, self.overruns0 = t0, overruns0
        link0 = link0 or {}
        self.r = {rid: {"ticks": 0, "seen": 0, "path": 0.0, "last": None, "stale": 0, "was_stale": False,
                        "rev": 0, "fast_rev": 0, "sign": 0, "rev_t": None, "spin": 0, "imu": None, "rtts": [],
                        "sent0": (link0.get(rid) or {}).get("sent", 0), "acks0": (link0.get(rid) or {}).get("acks", 0),
                        "trail": [], "fwd": None, "move_s": 0.0, "vsign": 0, "vt": None, "vrev": 0, "pend": None,
                        "judged": 0, "useless": 0, "tilt_s": 0.0, "tilt_hi_s": 0.0, "tilt_max": None}
                  for rid in robots}
        self.t_prev = None

    def tick(self, now: float, world, cmds: dict, stale_s: float, link: dict | None = None, acks=None) -> None:
        """One control-loop tick (called by the app's loop, under its lock). `world`: core.World or None; `cmds`:
        this tick's {robot: (vx, vy, wz, tag)}, body frame; `stale_s`: observation age that still counts as seen
        (param stale_stop_s); `link`: link.status(); `acks`: acks drained this tick ({"r": robot, "rtt": ms})."""
        dt = 0.0 if self.t_prev is None else min(max(now - self.t_prev, 0.0), 0.2)   # a stalled loop is not motion
        self.t_prev = now
        for rid, m in self.r.items():
            m["ticks"] += 1
            fwd = None
            obs = world.robots.get(rid) if world is not None else None
            if obs is not None and now - obs.t <= stale_s:
                m["seen"] += 1
            if obs is not None:
                p = (obs.t, obs.pose.x, obs.pose.y, obs.pose.yaw)
                last = m["last"]
                if last is None or p[0] > last[0]:   # a new camera observation (the same one repeats between frames)
                    if last is not None:
                        d = ((p[1] - last[1]) ** 2 + (p[2] - last[2]) ** 2) ** 0.5
                        if d < 0.5:   # bigger jumps are tag swaps / sim resets, not travel
                            m["path"] += d
                        else:
                            m["trail"].clear()
                    m["last"] = p
                    fwd = self._forward(m["trail"], p)
            c = cmds.get(rid)
            if c is not None:
                vx, _vy, wz, tag = c
                stale = tag == "stale"
                m["stale"] += stale and not m["was_stale"]
                m["was_stale"] = stale
                if abs(wz) > 0.1:
                    s = 1 if wz > 0 else -1
                    if m["sign"] and s != m["sign"]:
                        m["rev"] += 1
                        if m["rev_t"] is not None and now - m["rev_t"] < 1.0:
                            m["fast_rev"] += 1
                        m["rev_t"] = now
                    m["sign"] = s
                m["spin"] += abs(wz) > 0.8 and abs(vx) < 0.05
                moving = abs(vx) >= VX_MIN or abs(_vy) >= VX_MIN or abs(wz) >= 0.1
                m["move_s"] += dt * moving
                self._vx_reversal(m, now, vx, fwd)
                imu = ((link or {}).get(rid) or {}).get("imu") or {}
                tilt, age = imu.get("tilt_deg"), ((link or {}).get(rid) or {}).get("ack_age")
                if _num(tilt) and not (_num(age) and age > TILT_ACK_AGE_S):
                    m["tilt_max"] = tilt if m["tilt_max"] is None else max(m["tilt_max"], tilt)
                    if moving:
                        m["tilt_s"] += dt
                        m["tilt_hi_s"] += dt * (tilt > TILT_DEG)
            lvl = (((link or {}).get(rid) or {}).get("imu") or {}).get("level")
            if lvl in LEVELS and (m["imu"] is None or LEVELS.index(lvl) > LEVELS.index(m["imu"])):
                m["imu"] = lvl
        for a in acks or ():
            m = self.r.get(a.get("r"))
            if m is not None and isinstance(a.get("rtt"), (int, float)):
                m["rtts"].append(a["rtt"])

    @staticmethod
    def _forward(trail: list, p: tuple) -> float | None:
        """Camera forward speed (m/s along the heading) from this pose and one >= FWD_DT_S older (<= 0.5 s)."""
        trail.append(p)
        while len(trail) > 2 and p[0] - trail[1][0] >= FWD_DT_S:
            trail.pop(0)
        t0, x0, y0, _ = trail[0]
        if not FWD_DT_S <= p[0] - t0 <= 0.5:
            return None
        return ((p[1] - x0) * math.cos(p[3]) + (p[2] - y0) * math.sin(p[3])) / (p[0] - t0)

    @staticmethod
    def _vx_reversal(m: dict, now: float, vx: float, fwd: float | None) -> None:
        """Count vx sign flips (see VX_MIN above) for one robot and score the previous one. m["pend"] is the last
        counted reversal: [new sign, a camera sample came since, forward speed reached FWD_MIN the new way]. It is
        scored only when the next reversal arrives, so the last reversal of a run is never judged.
        `fwd`: camera forward speed this tick (m/s), None without a new sample."""
        pend = m["pend"]
        if pend is not None and fwd is not None:   # a camera sample since the last reversal: it can be judged
            pend[1] = True
            pend[2] = pend[2] or fwd * pend[0] >= FWD_MIN
        if abs(vx) < VX_MIN:
            return
        s = 1 if vx > 0 else -1
        if m["vsign"] and s != m["vsign"] and now - m["vt"] <= VX_GAP_S:
            m["vrev"] += 1
            if pend is not None and pend[1]:
                m["judged"] += 1
                m["useless"] += not pend[2]
            m["pend"] = [s, False, False]   # [new sign, judged, followed]
        elif m["vsign"] and s != m["vsign"]:
            m["pend"] = None                # stop-then-go: not chatter, nothing pending
        m["vsign"], m["vt"] = s, now

    def summary(self, now: float, overruns: int = 0, link: dict | None = None) -> dict:
        """The "metrics" block of summary.json. `overruns` and `link` are the same counters as in __init__, read now.
        Without a link (sim) sent / acked / loss are None. fast_rev_per_min is per minute of run time,
        vx_rev_per_min per minute of moving time. final = last pose seen [x, y, yaw]."""
        el = max(now - self.t0, 1e-6)
        out = {"time_s": round(el, 2), "loop_overruns": overruns - self.overruns0, "robots": {}}
        for rid, m in self.r.items():
            st = (link or {}).get(rid) or {}
            sent = st.get("sent", 0) - m["sent0"] if st else None
            acked = st.get("acks", 0) - m["acks0"] if st else None
            rtts = sorted(m["rtts"])
            n = max(m["ticks"], 1)
            out["robots"][rid] = {
                "seen_frac": round(m["seen"] / n, 3), "path_m": round(m["path"], 3), "stale_stops": m["stale"],
                "wz_reversals": m["rev"], "fast_reversals": m["fast_rev"],
                "fast_rev_per_min": round(m["fast_rev"] * 60 / el, 2), "spin_frac": round(m["spin"] / n, 3),
                "imu_worst": m["imu"], "sent": sent, "acked": acked,
                "loss": round(1 - acked / sent, 3) if sent else None,
                "rtt_p95_ms": rtts[min(len(rtts) - 1, int(0.95 * len(rtts)))] if rtts else None,
                "final": [round(v, 3) for v in m["last"][1:]] if m["last"] else None,
                "moving_s": round(m["move_s"], 1), "vx_reversals": m["vrev"],
                "vx_rev_per_min": round(m["vrev"] * 60 / m["move_s"], 1) if m["move_s"] > 0 else None,
                "vx_rev_useless": round(m["useless"] / m["judged"], 2) if m["judged"] else None,
                "tilt20_frac": round(m["tilt_hi_s"] / m["tilt_s"], 3) if m["tilt_s"] > 0 else None,
                "tilt_max_deg": round(m["tilt_max"], 1) if m["tilt_max"] is not None else None}
        return out

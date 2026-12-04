"""The one list of things anyone can tell the app to do (UI, fc.ctl, agents). Stdlib only.

Each operation has a dotted name, a label, an optional keyboard key, a safety class, typed parameters
and, optionally, an availability rule. `GET /api/ops` publishes the list (manifest); `POST /api/op
{"op": name, "args": {...}}` validates the arguments against it and runs it; `/state` carries
`avail[name] = {enabled, reason?, label?, args?}` computed here, so every client shows the same
enabled/disabled state and the same next arguments (e.g. the robots match.players will set next).

Replies: {"ok": true, "op": name, ...} or {"ok": false, "op": name, "code": <code>, "error": <text>}.
Codes: unknown_op, bad_args, refused (the app said no, e.g. "no match running"), unavailable.

Operations that share a key are mutually exclusive by their availability rules (P is pause / resume /
start-now; at most one is enabled at any time). Handlers only translate arguments into
the App's existing methods; no robot logic lives here. Availability rules run under the app lock and
must stay cheap (they are evaluated on every /state).

Entry points, all called by app.py: manifest(app), call(app, name, args), availability(app). The registry is filled
when this module is imported, by the @op decorators below; nothing here keeps state, opens files or starts threads.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable

from .play import GETUP_ASK

VERSION = 1
SAFETY = ("info", "match", "params", "motion", "confirm", "stop")   # what kind of effect the op has


@dataclass(frozen=True)
class P:
    """A parameter. type: str | num | int | bool | robot | robots | dict. choices may be a callable(app)."""
    type: str
    doc: str = ""
    required: bool = False
    choices: Any = None
    lo: float | None = None
    hi: float | None = None
    default: Any = None


@dataclass(frozen=True)
class Op:
    """One registered operation. `doc` is the help text clients show (manifest); `run(app, args)` is the handler,
    called with validated args; `group` is the manifest's grouping label."""
    name: str
    label: str
    doc: str
    group: str
    run: Callable[[Any, dict], dict]
    params: dict[str, P] = field(default_factory=dict)
    key: str | None = None
    safety: str = "info"
    extra: bool = False                          # pass unknown args through (tests take per-test keys)
    when: Callable[[Any], dict] | None = None    # availability: {} = enabled; {"reason": ...} = disabled
    ask: str | None = None                       # the question a UI asks before running it: only where a wrong
    # press is unsafe or loses something (Home: on the stand?, Ready / Get up: on the floor?, End match, stack off,
    # the app restart); Nov 30 owner: no question for harmless actions (Fit field, Autoplay start: Space stops it)


REGISTRY: dict[str, Op] = {}


def op(name, label, doc, group, /, *, key=None, safety="info", extra=False, when=None, ask=None, **params):
    """Decorator: register the handler `fn(app, args) -> dict | None` as operation `name` (None = {"ok": True}).
    The help text is the `doc` argument here, not the handler's docstring; **params are the P specs by argument
    name. A duplicate name or unknown safety class fails at import."""
    def deco(fn):
        assert name not in REGISTRY and safety in SAFETY, name
        REGISTRY[name] = Op(name, label, doc, group, fn, params, key, safety, extra, when, ask)
        return fn
    return deco


# ---- manifest, validation, dispatch --------------------------------------------------------------
def _choices(p: P, app) -> list | None:
    """The allowed values of p now (a callable is asked each time, e.g. the robot ids); None = any value."""
    c = p.choices(app) if callable(p.choices) else p.choices
    return list(c) if c is not None else None


def manifest(app) -> dict:
    """The GET /api/ops body: {version, ops: [{name, label, doc, group, key, safety, params, extra, ask}]}, with
    callable choices resolved now. Availability is not in it: that changes each tick and rides in /state."""
    out = []
    for o in REGISTRY.values():
        ps = {}
        for k, p in o.params.items():
            d = {"type": p.type, "required": p.required}
            for a in ("doc", "lo", "hi", "default"):
                if getattr(p, a) not in (None, ""):
                    d[a] = getattr(p, a)
            ch = _choices(p, app)
            if ch is not None:
                d["choices"] = ch
            ps[k] = d
        out.append({"name": o.name, "label": o.label, "doc": o.doc, "group": o.group, "key": o.key,
                    "safety": o.safety, "params": ps, "extra": o.extra, "ask": o.ask})
    return {"version": VERSION, "ops": out}


def _check(name: str, p: P, v, app) -> str | None:
    """The error text if v is not a valid value for parameter p, else None. A bool never passes as a number."""
    t = p.type
    if t == "num" and (isinstance(v, bool) or not isinstance(v, (int, float))):
        return f"{name} must be a number"
    if t == "int" and (isinstance(v, bool) or not isinstance(v, int)):
        return f"{name} must be an integer"
    if t == "bool" and not isinstance(v, bool):
        return f"{name} must be true or false"
    if t in ("str", "robot") and not isinstance(v, str):
        return f"{name} must be a string"
    if t == "dict" and not isinstance(v, dict):
        return f"{name} must be an object"
    if t == "robots" and not (isinstance(v, list) and v and all(isinstance(x, str) for x in v)):
        return f"{name} must be a non-empty list of robot ids"
    if t in ("num", "int") and ((p.lo is not None and v < p.lo) or (p.hi is not None and v > p.hi)):
        return f"{name} must be in [{p.lo}, {p.hi}]"
    ch = _choices(p, app)
    if ch is not None:
        bad = [x for x in (v if t == "robots" else [v]) if x not in ch]
        if bad:
            return f"{name} must be one of {ch}"
    return None


def validate(o: Op, args: dict, app) -> tuple[dict, list[str]]:
    """(clean args, errors). A missing optional parameter takes its default (a None default leaves it out); an
    unknown key is an error unless the op has extra=True, which passes it through unchecked."""
    errors, out = [], {}
    for k, p in o.params.items():
        if k not in args:
            if p.required:
                errors.append(f"missing {k}")
            elif p.default is not None:
                out[k] = p.default
            continue
        e = _check(k, p, args[k], app)
        if e:
            errors.append(e)
        else:
            out[k] = args[k]
    unknown = [k for k in args if k not in o.params]
    if unknown and not o.extra:
        errors.append(f"unknown argument(s) {unknown}; {o.name} takes {list(o.params) or 'none'}")
    elif o.extra:
        out.update({k: args[k] for k in unknown})
    return out, errors


FAIL_SAFE = ("stop", "estop")    # never refused for their arguments: bad or missing args act on every robot


def call(app, name: str, args: dict | None = None) -> dict:
    """Run one operation: validate the arguments, check its availability rule (under app.lock), run the handler
    (outside the lock: handlers take it themselves where they need it) and shape the reply as the module
    docstring says. stop and estop are never refused for their arguments."""
    args = {} if args is None else args
    o = REGISTRY.get(name)
    if o is None:
        return {"ok": False, "op": name, "code": "unknown_op", "error": f"unknown op {name!r}: GET /api/ops lists them"}
    if name in FAIL_SAFE:
        clean, errors = validate(o, args, app) if isinstance(args, dict) else ({}, ["args must be a JSON object"])
        if errors:   # like the legacy /action estop: a malformed stop/e-stop still stops everyone, and says so
            res = dict(o.run(app, {}) or {"ok": True})
            res["op"] = name
            res["warnings"] = res.get("warnings", []) + [f"bad arguments ({'; '.join(errors)}): applied to every robot"]
            return res
    elif not isinstance(args, dict):
        return {"ok": False, "op": name, "code": "bad_args", "error": "args must be a JSON object"}
    else:
        clean, errors = validate(o, args, app)
        if errors:
            return {"ok": False, "op": name, "code": "bad_args", "error": "; ".join(errors)}
    if o.when:
        with app.lock:
            why = o.when(app).get("reason")
        if why:
            return {"ok": False, "op": name, "code": "unavailable", "error": why}
    res = dict(o.run(app, clean) or {"ok": True})
    res["op"] = name
    if not res.get("ok"):
        res.setdefault("code", "refused")
        if "error" not in res:
            res["error"] = "; ".join(res.get("errors") or []) or "refused"
    return res


def availability(app) -> dict:
    """Caller holds app.lock. {name: {"enabled": bool, "reason"?, "label"?, "args"?}} for every op."""
    out = {}
    for o in REGISTRY.values():
        a = o.when(app) if o.when else {}
        out[o.name] = {"enabled": not a.get("reason"), **a}
    return out


# ---- availability rules ---------------------------------------------------------------------------
# A rule is fn(app) -> {} (enabled) or {"reason": text} (disabled). Optional "label" (the button's words now),
# "args" (what a press would send) and "state" keys ride along into /state avail[name] whether enabled or not.
def _flow_phase(app):
    """The running match's phase (play.MatchFlow), None with no match."""
    return app.flow.phase if app.flow else None


def _fk_place(app):
    """The free kick waits for the operator's KICK (match.kick) with the ball at the kicker's paw."""
    f = app.flow
    return bool(f and f.phase == "free_kick" and f.fk and f.fk["stage"] == "place")


def _need_match(app):
    return {} if app.flow else {"reason": "no match running"}


def _sim_only(app):
    return {} if app.sim is not None else {"reason": "sim only"}


def _active(app):
    """Ids of the robots this app controls."""
    return [r.id for r in app.active]


def _robots(app):
    """Every robot id in robots.json, controlled or not."""
    return list(app.cfg)


def _tests():
    from .app import TESTS           # local: app imports this module
    return TESTS


def _players_next(app):
    """match.players: the label says who plays now, the args are the next variant in the cycle (app.variants);
    disabled with one robot."""
    from .app import variants        # local: app imports this module
    opts = variants(_active(app))
    i = next((k for k, v in enumerate(opts) if v == app.playing), -1)
    nxt = opts[(i + 1) % len(opts)]
    cur = app.playing
    label = f"{len(cur)} players" if len(cur) > 1 else f"{cur[0].upper()} solo" if cur else "players"
    return {"label": label, "args": {"robots": nxt}} if len(opts) > 1 else {"label": label, "reason": "one robot"}


def _when_kickoff(app):
    """Kickoff: no match running, nothing else running but a warm-up, every playing robot unhalted and READY, and,
    with a free kick set on real robots, a kick controller on each robot that may kick (App.free_kick_refusal)."""
    if app.flow:                       # one match at a time: K used to say "Restart" and wipe a live match unasked
        return {"reason": "a match is running: Restart asks first"}
    if app.test and app.test.get("name") != "warmup":   # K ends a warm-up (the show: W, W, K), never
        # a goalie / offense / test run silently (mode.start asks first)
        return {"reason": f"{app.mode_busy()} is running: Space ends it first", "label": "Kickoff"}
    halted = [r for r in app.playing if app.halted(r)]
    if halted:
        return {"reason": app.halt_reason(halted)}
    unready = [w for w in (app.not_ready(r) for r in app.playing) if w]   # the same check as the mode tiles
    if unready:
        return {"reason": "; ".join(unready)}
    fk = app.free_kick_refusal()
    return {"reason": fk} if fk else {}


def _when_play_here(app):
    """Start: Kickoff's rule, without its label."""
    k = _when_kickoff(app)
    return {"reason": k["reason"]} if "reason" in k else {}


def _when_restart(app):
    """Restart: a match is running and every playing robot is unhalted and READY."""
    if not app.flow:
        return {"reason": "no match running"}
    halted = [r for r in app.playing if app.halted(r)]
    if halted:
        return {"reason": app.halt_reason(halted)}
    unready = [w for w in (app.not_ready(r) for r in app.playing) if w]
    return {"reason": "; ".join(unready)} if unready else {}


def _when_reposition(app):
    if not app.flow:
        return {"reason": "no match running"}
    ph = _flow_phase(app)
    return {"reason": "paused: Resume first"} if ph == "paused" else {"reason": "full time"} if ph == "full_time" else {}


def _when_start_now(app):
    if _flow_phase(app) in ("kickoff", "restart"):
        return {}
    return {"reason": "only while waiting for kickoff or a restart"}


def _when_kick(app):
    return {} if _fk_place(app) else {"reason": "only while the free kick waits for the ball at the paw"}


def _when_pause(app):
    if _flow_phase(app) in ("countdown", "play", "goal", "celebrate", "free_kick"):
        return {}
    return {"reason": "nothing to pause"}


def _when_resume(app):
    if _flow_phase(app) != "paused":
        return {"reason": "not paused"}
    # allowed: the others play on. Named by the ONE ready predicate (not_ready: latched, but also UNKNOWN / ERROR /
    # HOMED / BUSY), so P never reads plain "Resume" while a playing robot is not READY (the sim: its latch)
    out = [r for r in app.flow.cfg if r in app.estops or app.not_ready(r)]
    return {"label": f"Resume without {', '.join(r.upper() for r in out)}"} if out else {}


def _when_estop_clear(app):
    return _sim_only(app) or ({} if app.estops else {"reason": "no robot is e-stopped"})


# ---- handlers --------------------------------------------------------------------------------------
# Each handler below is fn(app, a) with `a` already validated, and returns the App method's reply dict. They carry
# no docstring on purpose: the text users see is the doc argument of @op, published in the manifest.

# ---- safety ---------------------------------------------------------------------------------------
@op("stop", "Stop", "Zero speed to every robot now; they stand still with legs on. Ends a running test; a match "
    "pauses instead (score kept: Resume, or End match).",
    "safety", key="Space", safety="stop")
def _stop(app, a):
    return app.stop()


@op("estop", "E-stop", "Legs off (damped drop) for one robot or all; latched until Ready re-arms it. "
    "An unknown robot id e-stops every robot (fail safe) and says so. fell=true is the card's Mark fallen (a fall "
    "the robot did not report): the same latch, so the next Get up really cycles the walker; a match pauses.",
    "safety", key="Esc", safety="stop",
    robot=P("str", "robot id; omit for all"), fell=P("bool", "Mark fallen: the card says FELL", default=False))
def _estop(app, a):
    rid = a.get("robot")
    res = app.estop(rid, fell=a.get("fell") is True)
    if rid not in (None, "", "all") and rid not in [r.id for r in app.active]:
        res["warnings"] = [f"unknown robot {rid!r}: e-stopped every robot"]
    return res


@op("estop.clear", "Clear e-stop", "Sim only: stands in for the Ready that re-arms a real robot.", "safety",
    when=_when_estop_clear, robot=P("robot", "omit for all", choices=_robots))
def _estop_clear(app, a):
    with app.lock:
        return app._estop_clear_sim(a.get("robot"))


# ---- match ----------------------------------------------------------------------------------------
def _play(app, action, **body):
    """A match action through App._play_action, under the app lock."""
    with app.lock:
        return app._play_action(action, body)


@op("match.kickoff", "Kickoff", "New match: robots walk to their kickoff spots, countdown, play. With the free_kick "
    "param on and two robots, a free kick comes first (its winner gets the first ball).", "match",
    key="K", safety="match", when=_when_kickoff)
def _kickoff(app, a):
    return _play(app, "kickoff")


@op("match.play_here", "Start", "New match from where everything is now (no kickoff walk): countdown, play. "
    "With the free_kick param on and two robots: a free kick, then the kickoff.",
    "match", safety="match", when=_when_play_here)          # no key: P (pause / resume) never starts a match
def _play_here(app, a):
    return _play(app, "play_here")


@op("match.restart", "Restart", "Start over: a new match at 0-0 from where everything is now (countdown, play; "
    "never a free kick).",
    "match", safety="match", when=_when_restart,
    ask="This match ends and a new one starts at 0-0, from where everything is now.",
    confirm=P("bool", "must be true", required=True, choices=[True]))
def _restart(app, a):
    return _play(app, "restart")


@op("match.start_now", "Start now", "Skip the wait for kickoff positions or a still ball.", "match",
    key="P", safety="match", when=_when_start_now)
def _start_now(app, a):
    return _play(app, "start_now")


# no key: the kicker's leg swings at once, next to the hand that placed the ball. P pauses in every free-kick stage
# (was: P = this op while the ball is placed, harmless when it only started a 3 s countdown)
@op("match.kick", "Kick", "Free kick: the ball is at the kicker's paw, the kick plays now (no countdown).", "match",
    safety="match", when=_when_kick)
def _kick(app, a):
    return _play(app, "kick")


@op("match.pause", "Pause", "Everyone holds still; the clock stops. A pause nobody resumes ends the match after "
    "pause_end_s (3 min).", "match", key="P", safety="match", when=_when_pause)
def _pause(app, a):
    return _play(app, "pause")


@op("match.resume", "Resume", "Countdown, then play continues.", "match", key="P", safety="match", when=_when_resume)
def _resume(app, a):
    return _play(app, "resume")


def _when_end_free_kick(app):
    f = app.flow
    return {} if f and f.phase == "free_kick" else {"reason": "no free kick running"}


@op("match.end_free_kick", "End free kick", "The free kick is over: straight to the kickoff (the first ball goes to "
    "the result so far; a running kick is stopped).", "match", safety="match", when=_when_end_free_kick)
def _end_free_kick(app, a):
    return _play(app, "end_free_kick")


@op("match.reposition", "Reset", "Robots walk back to their kickoff spots.", "match", key="R", safety="match",
    when=_when_reposition)
def _reposition(app, a):
    return _play(app, "reposition")


@op("match.end", "End match", "End the match now and show the final score.", "match", key="E", safety="match",
    when=_need_match, ask="Ends the match now: the score so far becomes the final score.",
    confirm=P("bool", "must be true", required=True, choices=[True]))
def _end(app, a):
    return _play(app, "end")


@op("match.touch", "Touches", "Referee touch counter +1 (or -1 to undo).", "match", key="T", safety="info",
    when=_need_match, delta=P("int", "+1 or -1", choices=[1, -1], default=1))
def _touch(app, a):
    return _play(app, "touch", delta=a["delta"])


@op("match.players", "Players", "Who plays: both robots or one alone. Resets the sim to kickoff spots.", "match",
    safety="match", when=_players_next, robots=P("robots", "robot ids that play", required=True, choices=_active))
def _players(app, a):
    return _play(app, "variant", playing=a["robots"])


@op("match.job", "Job", "A robot's job in the match: auto (by the ball), attack or defend (goalie).", "match",
    safety="match", when=_need_match, robot=P("robot", required=True, choices=_robots),
    job=P("str", required=True, choices=["auto", "attack", "defend"]))
def _job(app, a):
    return _play(app, "job", robot=a["robot"], job=a["job"])


# ---- show ------------------------------------------------------------------------------------------
def _when_warmup(app):
    """W toggles: while the warm-up runs it is "End warm-up"; otherwise refused during a match, another run, or
    with a halted playing robot."""
    t = app.test or {}
    if t.get("name") == "warmup":
        return {"label": "End warm-up", "state": "on"}
    if app.flow:
        return {"reason": "a match is running", "label": "Warm-up"}
    if t:
        return {"reason": f"{t.get('name')} is running: Stop first", "label": "Warm-up"}
    halted = [r for r in app.playing if app.halted(r)]
    if halted:
        return {"reason": app.halt_reason(halted), "label": "Warm-up"}
    return {"label": "Warm-up"}


@op("show.warmup", "Warm-up", "Show warm-up while the owner talks: each playing robot loops trot in place, a small circle, "
    "a side shuffle and a quick spin at its kickoff spot (inside the fence margin, away from the other robot), smoothed. "
    "Pressed again: robots walk to their kickoff spots facing the field and it ends. Stop / E-stop / a health hold "
    "end it at once. Then K = kickoff.", "match", key="W", safety="motion", when=_when_warmup,
    loops=P("int", "move-table loops, then to the spots and end; 0 = until W again (or K)", lo=0, hi=20, default=0))
def _warmup(app, a):
    return app.warmup(a["loops"])


# ---- Play modes ------------------------------------------------------------------------------------
@op("mode.start", "Start mode", "Play screen modes. goalie: test goalie for `seconds`. offense: the robot attacks and "
    "scores, then waits for a person to put the ball back in play and attacks again until `seconds` are up (autoplay "
    "reset=none after_roll=attack: it never carries the ball back). human: a match with one robot (human vs pupper). "
    "pvp: both robots. Matches last `seconds` (sets match_s). Refused while another mode or match runs unless "
    "replace=true, which ends it first (the UI asks).", "match", safety="motion",
    mode=P("str", required=True, choices=["goalie", "offense", "human", "pvp"]), robot=P("robot", choices=_robots),
    seconds=P("num", "how long: goalie / offense run, or the match length", lo=10, hi=1800),
    replace=P("bool", "end what runs now first", default=False))
def _mode_start(app, a):
    return app.start_mode(a["mode"], a.get("robot"), a.get("seconds"), a["replace"])


# ---- robots (ssh to the Pi; results stream into /state ops[robot]) --------------------------------
# the operator's Yes: the server state time t of the screen they confirmed on. A latch set after it refuses the op
# ("E-STOP pressed after you confirmed: nothing moved"), and the op's success never clears such a latch (app.robot_op)
SEEN_T_DOC = "state t (server clock) the operator confirmed on; a latch set after it refuses the op"


def _robot(app, op_name, a, **extra):
    """A robot op through App.robot_op: fcctl over ssh on a worker thread. The reply only says it started; the
    result arrives in /state ops[robot]."""
    return app.robot_op({"robot": a["robot"], "op": op_name, **extra})


def _real_robots(app):
    """Robot ops ssh the real Pi: in the sim that would move a robot nobody is watching (dry-run only prints)."""
    if app.sim is not None and not app.dry_run_ops:
        return {"reason": "sim: no real robot (start with --dry-run-ops to see the commands)"}
    return {}


def _when_battery(app):
    """The battery ADC shares the IMU's I2C bus: read it only while nothing drives the robots (idle). The app also
    reads it by itself every BATTERY_POLL_S while idle (App._battery_watch)."""
    r = _real_robots(app)
    if r or app.mode == "idle":
        return r
    return {"reason": f"{app.mode_busy() or app.mode} is running: Battery reads the I2C bus the IMU uses, so only "
                      "while idle (Stop / End match first)"}


@op("robot.ready", "Ready", "fcctl ready: stack off -> homes the legs (robot on the stand) and stops; homed -> stands, "
    "starts the link and re-arms an e-stop. Run it again for the next step. Needs a robot.status at most 15 s old; "
    "homing (phase off) also needs home=true.", "robot", safety="confirm",
    ask="Stands it up if homed, starts the link, re-arms an E-stop; with home=true (stack off) it HOMES the legs: "
        "robot on the stand. Area clear, E-STOP (Esc) in reach?",
    when=_real_robots, robot=P("robot", required=True, choices=_robots), confirm=P("bool", "must be true", required=True, choices=[True]),
    home=P("bool", "true only to HOME the legs from phase off (robot on the stand)", default=False),
    pov=P("bool", "start the robot POV feed (fcctl cam start) once ready; default: on if robots.json has a cam_url"),
    seen_t=P("num", SEEN_T_DOC))
def _ready(app, a):
    from .play import ready_refusal   # local: play is imported by app, which imports this module
    rid = a["robot"]
    why = ready_refusal(app.robot_phase.get(rid), app.phase_age(rid), a["home"])
    if why:
        return {"ok": False, "error": why}
    # home=false -> fcctl ready --no-home: refused on the Pi if the stack died since the status check
    return _robot(app, "ready", a, confirm=True, home=a["home"], **{k: a[k] for k in ("pov", "seen_t") if k in a})


@op("robot.getup", "Get up", "fcctl getup: a fallen / e-stopped robot back into play WITHOUT homing (~20 s): tilt gate "
    "(refuses unless the IMU says upright: set it on its belly or feet), re-arm, stand, link. The stack must be running "
    "(else it needs Ready with homing, on the stand); an IMU-fault latch (imu_*) stays down (check the IMU, then Ready). "
    "A match pauses while a player is down; after Get up, P resumes (the robot rejoins after a short hold). "
    "E-stop still wins.", "robot",
    safety="confirm", ask=GETUP_ASK, when=_real_robots, robot=P("robot", required=True, choices=_robots),
    confirm=P("bool", "must be true", required=True, choices=[True]), seen_t=P("num", SEEN_T_DOC))
def _getup(app, a):
    return _robot(app, "getup", a, confirm=True, **({"seen_t": a["seen_t"]} if "seen_t" in a else {}))


@op("robot.down", "Lie down", "fcctl down: gentle lie-down, then the stack stops (keep_stack keeps it homed).", "robot",
    safety="motion", when=_real_robots, robot=P("robot", required=True, choices=_robots), keep_stack=P("bool", default=False))
def _down(app, a):
    return _robot(app, "down", a, keep_stack=a["keep_stack"])


@op("robot.status", "Status", "fcctl status: phase, bridge, latch, Pi health.", "robot",
    when=_real_robots, robot=P("robot", required=True, choices=_robots))
def _status(app, a):
    return _robot(app, "status", a)


@op("robot.battery", "Battery", "fcctl battery: the robot's battery now (percent, volts) from the stock "
    "check_batt_voltage.py. Only while idle (the app also reads it every 90 s then): it reads the ADC on the I2C bus "
    "the IMU shares.", "robot",
    when=_when_battery, robot=P("robot", required=True, choices=_robots))
def _battery(app, a):
    return _robot(app, "battery", a)


@op("robot.stop_stack", "Stop stack", "fcctl stop: stop the robot stack (legs off).", "robot", safety="stop",
    when=_real_robots, robot=P("robot", required=True, choices=_robots))
def _stop_stack(app, a):
    return _robot(app, "stop", a)


@op("robot.bridge", "Bridge", "Start or stop the link bridge on the Pi.", "robot", safety="motion",
    when=_real_robots, robot=P("robot", required=True, choices=_robots), on=P("bool", required=True))
def _bridge(app, a):
    return _robot(app, "bridge_start" if a["on"] else "bridge_stop", a)


@op("robot.stage", "Stage", "Copy fc/robot to the Pi (rsync) with the link key.", "robot",
    when=_real_robots, robot=P("robot", required=True, choices=_robots))
def _stage(app, a):
    return _robot(app, "stage", a)


@op("robot.imu_test", "IMU test", "Record the IMU for some seconds (robot powered, still).", "robot",
    when=_real_robots, robot=P("robot", required=True, choices=_robots), seconds=P("int", lo=1, hi=900, default=600),
    mode=P("str", choices=["bno", "ros", "auto"]), condition=P("str"))
def _imu(app, a):
    return _robot(app, "imu_test", a, **{k: a[k] for k in ("seconds", "mode", "condition") if k in a})


# ---- app ------------------------------------------------------------------------------------------
def _when_source(app):
    """The Sim / Play switch: needs the launcher's restart hook and an app with nothing running (App.busy_reason)."""
    if app.restart_hook is None:
        return {"reason": "started without the launcher: restart with the other --source"}
    why = app.busy_reason()
    return {"reason": why} if why else {}


@op("app.source", "Mode", "Switch between Simulation (sim) and Play (camera: field camera, real robots). Restarts the app "
    "with the same flags and the loaded preset (unsaved live params are lost); refused while a match, test or robot "
    "operation runs.", "app", safety="motion", when=_when_source,
    ask="Restarts the app in the other mode: link, camera and robots stop for a few seconds. The loaded preset is kept; "
        "unsaved live param changes are lost.",
    source=P("str", required=True, choices=["sim", "camera"]), confirm=P("bool", "must be true", required=True, choices=[True]))
def _source(app, a):
    return app.switch_source(a["source"])


# ---- tests, params, presets, sim ------------------------------------------------------------------
@op("test.run", "Run test", "Start a test run (drive, goto, step, deadman, push_ball, goalie, match, sim_eval, autoplay). "
    "Per-test keys pass through (step: vx vy wz seconds; goto: target; deadman: vx mute_s; goalie / push_ball: seconds "
    "(default test_timeout_s); sim_eval: args; "
    "autoplay: minutes alternate reset after_roll reset_vx).",
    "test", safety="motion", extra=True, test=P("str", required=True, choices=lambda app: _tests()),
    robot=P("robot", choices=_robots), scenario=P("str"))
def _test(app, a):
    with app.lock:
        return app._start_test(a)


def _auto_robot(app):
    """Autoplay's robot: the one playing solo, else the first active robot."""
    act = _active(app)
    return app.playing[0] if len(app.playing) == 1 and app.playing[0] in act else (act or [None])[0]


def _when_autoplay(app):
    """Autoplay: refused while any test runs or its robot is halted; else the label and args name the robot."""
    if app.test:
        return {"reason": "autoplay is running: Space stops it" if app.test.get("name") == "autoplay"
                else f"{app.test.get('name')} is running: Stop first", "state": "on" if app.test.get("name") == "autoplay" else None}
    rid = _auto_robot(app)
    if rid is None:
        return {"reason": "no active robot"}
    if app.halted(rid):
        return {"reason": f"{rid} halted ({app.halted(rid)})"}
    return {"label": f"Autoplay {rid.upper()}", "args": {"robot": rid}}


@op("autoplay.start", "Autoplay", "Hands-off solo demo loop: attack the ball wherever it is, score, bring the ball back "
    "to the centre spot slowly, back off, attack again (alternating goals); a ball left in a net shows \"please roll the "
    "ball out\" and waits. Ends after `minutes` (0 = until Stop) or on Stop / E-stop / IMU / motion-link loss.", "test",
    safety="motion", when=_when_autoplay,
    robot=P("robot", choices=_robots), minutes=P("num", "0 = until Stop", lo=0, hi=240, default=10),
    alternate=P("bool", "attack the other goal each cycle", default=True),
    reset=P("str", "after a goal: centre = dribble the ball to the centre spot, none = attack from where it is",
            choices=["centre", "none"], default="centre"),
    after_roll=P("str", "ball rolled out of a goal by a person: centre first, or attack at once",
                 choices=["centre", "attack"], default="centre"),
    reset_vx=P("num", "walking speed while bringing the ball back, m/s", lo=0.05, hi=0.3, default=0.15),
    confirm=P("bool", "set by the UI's question", choices=[True]))
def _autoplay(app, a):
    a = {k: v for k, v in a.items() if k != "confirm"}
    with app.lock:
        return app._start_test({"test": "autoplay", "robot": a.pop("robot", None) or _auto_robot(app), **a})


@op("freeplay.start", "Free play", "Brain on every active robot with the current params (no match flow).", "test",
    safety="motion")
def _freeplay(app, a):
    with app.lock:
        if app.flow is not None:
            return app._match_running()
        app._begin("play", None)
    return {"ok": True}


@op("teleop", "Drive", "Drive test only: fractions of max_* in [-1, 1].", "test", safety="motion",
    robot=P("robot", required=True, choices=_robots), vx=P("num", lo=-1, hi=1, default=0),
    vy=P("num", lo=-1, hi=1, default=0), wz=P("num", lo=-1, hi=1, default=0))
def _teleop(app, a):
    return app.action({"action": "teleop", **a})


@op("params.set", "Set params", "Live params (validated; unknown keys refused). Kept until restart or preset load.",
    "params", safety="params", values=P("dict", required=True))
def _params(app, a):
    return app.set_params(a["values"])


@op("preset.load", "Load preset", "Base params + the preset's keys (presets never stack).", "params", safety="params",
    name=P("str", required=True, choices=lambda app: app.presets()))
def _preset_load(app, a):
    res = app.preset({"op": "load", "name": a["name"]})
    if res.get("ok") and res.get("errors"):
        res["warnings"] = res.pop("errors")
    return res


@op("preset.base", "Base params", "Back to params.json + defaults.", "params", safety="params")
def _preset_base(app, a):
    return app.preset({"op": "base"})


@op("preset.save", "Save preset", "Save the keys that differ from base under a name.", "params", safety="params",
    name=P("str", required=True))
def _preset_save(app, a):
    return app.preset({"op": "save", "name": a["name"]})


@op("sim.reset", "Reset sim", "Sim only: put robots and ball at a scenario.", "test", when=_sim_only,
    scenario=P("str", default="kickoff"))
def _sim_reset(app, a):
    return app.action({"action": "reset", "scenario": a["scenario"]})


@op("score.reset", "Reset score", "Free-play score back to 0-0.", "test")
def _score_reset(app, a):
    return app.action({"action": "score_reset"})


def _when_recalibrate(app):
    if app.eye is None:
        return {"reason": "camera only (sim has no calibration)"}
    return {} if app.mode == "idle" else {"reason": f"{app.mode} is running: recalibrate only while idle"}


@op("eye.recalibrate", "Recalibrate", "Camera only, idle only: full re-fit of lens, field size and camera pose from the "
    "four corner tags (empty field, up to ~8 s); the field size follows. The old calibration stays if the fit fails.",
    "camera", safety="params", when=_when_recalibrate,
    confirm=P("bool", "set by the UI's question", choices=[True]))
def _recalibrate(app, a):
    return app.recalibrate(timeout=8.0)


def _when_goals(app):
    why = app.goals_busy()
    return {"reason": why} if why else {}


def _when_field(app):
    why = app.goals_busy("change the field size")
    return {"reason": why} if why else {}


@op("field.size", "Field size", "Camera only, idle only: the field measured between corner-tag centres (m) into "
    "config/field.json (length, width; every other key and the goal edit kept). Live at once: the fallback size and "
    "the rectangle the next Fit field puts the corner tags on (eye_fit_measured_field); a calibrated camera keeps its "
    "fitted size until that Fit field (reply fit_needed).", "camera", safety="params", when=_when_field,
    length=P("num", "metres between the west and east corner-tag centres", required=True, lo=1.0, hi=10.0),
    width=P("num", "metres between the south and north corner-tag centres", required=True, lo=0.8, hi=8.0))
def _field_size(app, a):
    return app.field_size(float(a["length"]), float(a["width"]))


@op("goals.nudge", "Move goal", "Camera only, idle only: move one goal mouth on the fitted field (metres, camera field "
    "frame): dx along the length (+ = east), dy sideways (+ = north), dw widens both mouths. Live at once (brains, "
    "keeper, referee, overlays); goals.save keeps it over a restart.", "camera", safety="params", when=_when_goals,
    goal=P("str", "west (blue's goal) or east (red's)", required=True, choices=["west", "east"]),
    dx=P("num", lo=-0.1, hi=0.1, default=0.0), dy=P("num", lo=-0.1, hi=0.1, default=0.0),
    dw=P("num", lo=-0.1, hi=0.1, default=0.0))
def _goals_nudge(app, a):
    return app.goals_nudge(a["goal"], float(a["dx"]), float(a["dy"]), float(a["dw"]))


@op("goals.save", "Save goals", "Camera only, idle only: write the goal edit to config/field.json (goal_edit), so it "
    "survives a restart.", "camera", safety="params", when=_when_goals)
def _goals_save(app, a):
    return app.goals_save()


@op("goals.reset", "Reset goals", "Camera only, idle only: back to the fitted goals (mouths centred on each end, "
    "field.json width) and remove the saved edit.", "camera", safety="params", when=_when_goals,
    ask="Back to the fitted goals: both goal lines, mouth centres and width. The saved goal edit is removed.",
    confirm=P("bool", "set by the UI's question", choices=[True]))
def _goals_reset(app, a):
    return app.goals_save(reset=True)


@op("ballcal", "Ball colour", "Camera only: ball HSV range at pixel (x, y) or (u, v) in [0, 1], else the most likely "
    "blob; show=true only reports.", "camera", extra=True)
def _ballcal(app, a):
    return app.ballcal(a)


def _when_ball(app):
    why = app.ball_busy()
    return {"reason": why} if why else {}


def _when_ball_pick(app):
    if app.eye is None:
        return {"reason": "camera only: the ball colour is picked on the field camera"}
    return _when_ball(app)


@op("ball.use", "Ball", "Idle only: switch to a saved ball (purple / orange): its colour and radius, live (eye, brains, "
    "sim) and saved (ball_profiles.json; the active one also in ball_color.json and field.json ball_radius).", "camera",
    safety="params", when=_when_ball, profile=P("str", "which ball", required=True, choices=["purple", "orange"]))
def _ball_use(app, a):
    return app.ball_use(a["profile"])


@op("ball.radius", "Ball size", "Idle only: the active ball's radius in cm, live (eye ball height and expected size, "
    "brains, sim) and saved with its profile and in field.json.", "camera", safety="params", when=_when_ball,
    cm=P("num", "radius, cm", required=True, lo=3.0, hi=20.0))
def _ball_radius(app, a):
    return app.ball_set_radius(float(a["cm"]))


@op("ball.pick", "Pick ball colour", "Camera only, idle only: sample the ball's colour at (u, v) in [0, 1] of the camera "
    "frame (the ball's pixel); applied live and saved into the active ball's profile.", "camera", safety="params",
    when=_when_ball_pick, u=P("num", required=True, lo=0.0, hi=1.0), v=P("num", required=True, lo=0.0, hi=1.0))
def _ball_pick(app, a):
    return app.ball_pick(float(a["u"]), float(a["v"]))

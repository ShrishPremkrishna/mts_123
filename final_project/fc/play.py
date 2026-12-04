"""Play screen logic (stdlib): match flow, plain-words labels, decision ticker, stop banners and
per-robot health lights. app.py owns the loop and calls these; nothing here moves a robot.

Match flow (one `match` run with flow=True):

    kickoff --robots at their spots + ball at rest at centre--> countdown --> play
    play --goal--> goal (pause) --> restart (ball seen at rest anywhere in the field) --> countdown
                                    (or kickoff again when restart_mode = kickoff)
    play --goal, celebrate_style spin|wiggle--> celebrate (scorer turns on the spot inside the fence margin,
                                    the other robot holds or walks to its spot) --> kickoff / restart
    any --pause--> paused --resume--> countdown (if it was play) / where it was
    paused --no resume for pause_end_s (the clock waits while a robot op runs)--> event "pause_timeout": the app
                                    ends the match like End match (the floor, Nov 30: a forgotten pause kept the run
                                    and its video open for 12 min)
    play --clock out--> full_time
    free_kick (free_kick param: blue | red | toss, two robots): walk --kicker at its spot--> place --the operator's
                                    KICK (ball at rest at the kicker's paw is shown, not required)--> kick --goal /
                                    saved / missed / unclear / failed--> result --END FREE KICK--> kickoff (a robot
                                    out before there is a result: abandoned). The winner (goal: the kicker; saved /
                                    missed: the goalie) gets the first ball: that kickoff's ball spot is
                                    free_kick_ball_m toward its side. A free-kick goal does not count in the score.

The clock runs only in play. Robots hold still in countdown, goal, restart, paused (an ordinary stop: it ramps
down at decel_vx; only the operator STOP / E-STOP and a halt or lost link zero at once, App._decide).

Warmup (show.warmup): a short move table per robot at its kickoff spot while the owner talks, then back to the spot.

Also here: AutoPlay (the solo attack / bring-the-ball-back loop of the autoplay test), Ticker (the decision feed),
banners() / safety_banners() / estop_view() (why a robot is stopped), robot_state() (the robot card's one state and
its one action), health() and link_quality() (traffic lights), op_failure() (why a Home / Ready / Get up failed).

Conventions: pure logic, no threads, sockets or files. App (app.py) calls the stateful classes (MatchFlow, AutoPlay,
Warmup, Ticker) with its lock held. Every `now` is the caller's time.monotonic(), seconds; positions are metres in
the play frame (goals.py: origin midway between the goals, +x east, +y north; blue defends west and attacks east),
angles radians.
What a robot should do leaves here as a (kind, arg) pair that App._decide turns into a Cmd: "stop" (zero, arg = the
tag shown as its action), "goto" (the brain walks to a pose), "brain" (the brain plays a role), "app" (a ready-made
Cmd), "kick" (a leg-kick request for the link; the motion command is zero).
"""
from __future__ import annotations

import math
import random
import time
from collections import deque

from .core import Cmd, Field, RobotCfg, World

# Flow params. app.py merges FLOW_DEFAULTS into its params (live-editable; FLOW_LIMITS / FLOW_CHOICES are their ranges
# and choices) and passes the live params to MatchFlow.update() every tick. Not here: match_s and restart_mode (app.py).
FLOW_DEFAULTS = {
    "countdown_s": 3.0,          # still before play starts / resumes
    "goal_pause_s": 2.0,         # goal flash; robots stop
    "ball_settle_s": 1.0,        # ball seen at rest this long -> play may (re)start
    "ball_rest_m": 0.04,         # "at rest": stays within this distance
    "ball_centre_tol_m": 0.15,   # kickoff: ball this close to the centre spot
    "kickoff_x_frac": 0.27,      # kickoff spots at x = -/+ frac * length (blue west, red east)
    "celebrate_style": "none",   # after a goal: none (goal pause) | spin | wiggle (scorer, on the spot)
    "celebrate_s": 2.0,          # ...this long
    "celebrate_wz": 1.5,         # ...turn rate, rad/s (brain.shape clamps to max_wz and ramps by accel_wz)
    "celebrate_other": "still",  # the robot scored on: still | walk (to its kickoff spot, WALK_VX)
    "pause_end_s": 180.0,        # a match paused this long with no resume ends by itself (summary + video closed)
    "free_kick": "off",          # before the first kickoff (two robots): off | blue | red (kicker) | toss
    "free_kick_foot": "right",   # kicking paw: right | left (right is the foot proven on the stock stack)
    "free_kick_dist_m": 0.9,     # ball centre to the goalie's goal line, on the goal centre line
    "free_kick_aim_m": 0.15,     # the kicker aims this far off the goal centre, on free_kick_aim_side (owner Dec 3:
                                 # "slightly middle right"); the keeper starts on the other side (free_kick_keeper_y_m)
    "free_kick_aim_side": "foot",    # foot | random | left | right (the kicker's own side). foot = the kicking
                                     # paw's side: a right-paw kick pushes the ball right (sim -3.4 deg, Nov 16);
                                     # aimed the other way it bends back into the keeper (sim Dec 3: 0 of 9 scored)
    "free_kick_place_tol_m": 0.06,   # placed ball centre within this of the paw target (camera gate)
    # the goalie during the free kick only (show): it moves toward the ball, late and slow, so the shot can go in
    "free_kick_keeper_dist_m": 0.12,  # on the goal line: its centre this far in front of it (play: goalie_dist 0.25)
    "free_kick_keeper_y_m": 0.25,     # ...and this far off the goal centre on the side away from the aim, until the
                                      # ball moves (it starts out of position: the shot passes before it gets there)
    "free_kick_keeper_vmax": 0.15,    # top speed along the line, m/s (play: goalie_vmax 0.45)
    "free_kick_keeper_lag_s": 0.5,    # reacts to the ball as it was this long ago (play preset: gk_lag_s)
    "free_kick_ball_m": 0.4,     # first kickoff after a free kick: the ball spot this far toward the winner's side
}
FLOW_LIMITS = {"countdown_s": (0.0, 10.0), "goal_pause_s": (0.5, 10.0), "ball_settle_s": (0.2, 5.0),
               "ball_rest_m": (0.01, 0.3), "ball_centre_tol_m": (0.05, 0.5), "kickoff_x_frac": (0.1, 0.45),
               "celebrate_s": (0.5, 6.0), "celebrate_wz": (0.3, 2.0), "pause_end_s": (10.0, 1800.0),
               "free_kick_dist_m": (0.6, 1.6), "free_kick_aim_m": (0.0, 0.5), "free_kick_place_tol_m": (0.02, 0.20),
               "free_kick_keeper_dist_m": (0.12, 0.4), "free_kick_keeper_vmax": (0.05, 0.45),
               "free_kick_keeper_lag_s": (0.0, 1.0), "free_kick_ball_m": (0.0, 0.8),
               "free_kick_keeper_y_m": (0.0, 0.5)}
RESTART_MODES = ["ball_rest", "kickoff"]
FLOW_CHOICES = {"celebrate_style": ["none", "spin", "wiggle"], "celebrate_other": ["still", "walk"],
                "free_kick": ["off", "blue", "red", "toss"], "free_kick_foot": ["right", "left"],
                "free_kick_aim_side": ["foot", "random", "left", "right"]}
SHOW_MARGIN_M = 0.28      # fence margin for show moves when the brain's wall_margin_m is 0 (off)
# Every show walk (kickoff spot, celebrate step-in and walk to the spot, warm-up back to the spot): one calm speed in
# the slow gait (below the brain's gait_lo 0.45). The brain's goto keeps the fence and robot guards like play.
WALK_VX = 0.35
CEL_STEP_IN_S = 3.0       # celebrate: at most this long stepping back inside the fence margin first
CEL_SLACK_M = 0.08        # ...spin only this far inside it (a scoring robot coasts on; the camera pose lags)
CEL_WIGGLE_S = 0.35       # wiggle: turn direction flips this often
JOBS = ["auto", "attack", "defend"]     # MatchFlow.roles values: the operator's job per robot (auto: the brain decides)
# Free kick (MatchFlow phase "free_kick")
FK_JUDGE_S = 5.0          # after the ball first moves: no goal by then = no goal
FK_NO_KICK_S = 28.0       # after the kick request: the ball never moved and no terminal status = the kick failed
                          # (longer than the bridge's own worst case, ~22 s with the 2 + 2 s slot, so its "failed" decides first)
FK_ACK_S = 1.5            # no kick status at all this long after the request = the kick failed
FK_ARM_DELAY_S = 1.0      # place stage: the kicker stands still this long, then switches into the kick pose (armed)
FK_REARM_MAX = 3          # arming that ends (refused / failed / link gap) is tried again this often, then no more
                          # controller switching while the ball is placed: KICK does the whole kick (switch, blend, clip)
FK_MOVED_M = 0.10         # the ball moved this far from where it rested (or rolls at FK_MOVED_V) = kicked
FK_MOVED_V = 0.3
FK_BACK_M = 0.15          # ball this much farther from the goal line than its closest point = no goal
FK_UNSEEN_S = 1.0         # ball not seen this long after it moved (no goal) = unclear
FK_NEAR_M = 0.12          # goalie this close to the ball (beyond the two radii) after the kick = a save
# FIRST_BALL_*: dormant with MatchFlow.hold (never set: the first ball is now the kickoff ball spot, free_kick_ball_m)
FIRST_BALL_HOLD_S = 4.0   # the free-kick loser holds at most this long in the first play
FIRST_BALL_NEAR_M = 0.05  # ...until the winner's body comes this close to the ball (beyond the two radii)
FIRST_BALL_MOVED_M = 0.20  # ...or the ball moves this far
# paw target (ball centre) in the kicker's body frame (x ahead, y left), m; notes/kick-integration-study.md
PAW = {"right": (0.258, -0.046), "left": (0.258, 0.040)}
KICK_TERMINAL = ("done", "aborted", "failed", "refused")    # bridge kick phases after which that kick id is over (SPEC)

# brain debug phase -> short action label (robot card, field chip)
ACTION = {
    "route": "circling the ball", "chase": "chasing the ball", "carry": "pushing to goal", "shot": "shooting",
    "follow": "following through", "backoff": "backing off", "jockey": "shadowing", "hold_goal": "guarding the goal",
    "guard": "blocking", "block": "blocking", "return": "back to goal", "clear": "clearing",
    "ball_lost": "looking for ball", "pose_stale": "can't see itself",
    "goto": "to kickoff spot", "goto_turn": "facing the field", "goto_done": "in position",
    "corner_hold": "leaving the corner ball", "sweep": "sweeping off the line",
}
# app-made stop tags -> action label
STOP_ACTION = {
    "stale": "can't see itself", "imu_bad": "stopped: IMU", "mux_lost": "stopped: motion link",
    "brain_error": "stopped: error", "benched": "benched", "countdown": "get ready", "goal": "goal!",
    "wait_ball": "waiting for ball", "paused": "paused", "full_time": "full time", "idle": "idle",
    "celebrate": "celebrating", "warmup": "warming up", "rejoining": "back up: rejoining",
    "tilt": "tilted: holding speed", "fk_place": "waiting for the ball", "kick": "kicking",
    "fk_result": "free kick over", "fk_keeper": "in goal, waiting for the kick", "first_ball": "waits: other robot has the first ball",
}
# brain phase -> ticker sentence (what it decided, in plain words)
TICKER = {
    "route": "circling round the ball to get behind it", "carry": "pushing the ball at the goal",
    "shot": "shooting from range", "jockey": "shadowing goal-side, waiting for an opening",
    "guard": "guarding the goal mouth", "block": "stepping out to block", "return": "running back to its goal",
    "clear": "clearing the ball away from its goal",
    "ball_lost": "lost the ball: holding still", "hold_goal": "lost the ball: guarding the goal centre",
    "pose_stale": "can't see its own tag: stopped",
    "goto": "walking to its kickoff spot", "goto_done": "in position",
    "corner_hold": "ball stuck in a corner: standing off for the referee",
    "sweep": "sweeping a dead ball off its goal line, out to the side",
}


def name(rid: str) -> str:
    """Display name of a robot id or team: first letter in capitals ("blue" -> "Blue")."""
    return rid[:1].upper() + rid[1:]


def show_margin(params: dict) -> float:
    """Robot centre keeps this far from every fence during show moves: the brain's wall_margin_m, else 0.28 m."""
    m = params.get("wall_margin_m") or 0.0
    return float(m) if m > 0 else SHOW_MARGIN_M


def kickoff_spot(team: str, field: Field, frac: float) -> tuple[float, float, float]:
    """Kickoff spot (x, y, yaw): blue on the west -frac*length line facing east, red mirrored."""
    blue = team == "blue"
    return (-frac * field.length if blue else frac * field.length, 0.0, 0.0 if blue else math.pi)


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def phase_key(phase) -> str:
    """Brain debug phase -> ACTION / TICKER key: clear_* -> clear, sweep_* -> sweep, ball_lost* -> ball_lost, dr_X (dribble) -> X."""
    p = str(phase or "")
    if p.startswith("dr_"):
        return p[3:]
    if p.startswith("clear"):
        return "clear"
    if p.startswith("sweep"):
        return "sweep"
    if p.startswith("ball_lost"):
        return "ball_lost"
    return p


def action_label(dbg: dict | None, tag: str = "") -> str:
    """Short label for what a robot is doing right now."""
    head = (tag or "").split(":")[0]
    if head in STOP_ACTION:
        return STOP_ACTION[head]
    return ACTION.get(phase_key((dbg or {}).get("phase")), "idle")


class MatchFlow:
    """The match as a state machine: score, clock, phase, and what each playing robot does in that phase.

    Phases (self.phase; transitions in the module docstring): free_kick | kickoff | countdown | play | goal |
    celebrate | restart | paused | full_time. Only _set() changes the phase. The free kick has its own stages in
    self.fk["stage"]: walk -> place -> kick -> result (fields: _fk_begin).

    Driven by App, once per loop tick: update() advances it from the World (camera or sim), the brains' debug dicts
    and the referee's goal events, and returns events for App to act on; command(rid) says what each robot does this
    tick; json() is /state "flow". Operator actions (pause / resume / force_start / end_free_kick / reposition)
    return False when they do not apply in the current phase.
    """

    def __init__(self, robots: list[RobotCfg], field: Field, now: float, kickoff: bool = True,
                 restart_mode: str = "ball_rest", free_kick: str | None = None, rng: random.Random | None = None,
                 params: dict | None = None):
        """free_kick: the kicker team, "toss" (drawn here with rng) or None. A free kick needs two robots of two
        teams; it starts the match, then the kickoff follows. params: the flow params at the start (the free-kick
        geometry; update() refreshes them every tick)."""
        self.cfg = {r.id: r for r in robots}        # the playing robots (App swaps it on Who plays)
        self.field = field
        self.restart_mode = restart_mode            # fallback when the live params carry no restart_mode
        self.score = {"blue": 0, "red": 0}
        self.touches = 0                            # the referee's touch counter (App: match action "touch")
        self.clock = 0.0                            # seconds of play so far (runs in phase play only)
        self.goals: list[dict] = []                 # goal log: {team, clock, n}
        solo = len(robots) == 1
        self.roles = {r.id: "attack" if solo else "auto" for r in robots}   # per robot: one of JOBS (play phase)
        self.in_pos: dict[str, bool] = {}           # kickoff: robot at its spot (or not waited for, see self.out)
        self.ball_ok = False                        # the ball gate of the current phase is met (_ball_at_rest)
        self._ball: deque = deque()                 # ball-at-rest history: (now, x, y), cleared on every phase change
        self.phase = ""
        self.paused_from = ""                       # the phase Resume goes back to (play / countdown: via a countdown)
        self.pause_why = ""                         # why it paused, for the prompt ("E-STOP: BLUE, RED")
        self.t_pause = now                          # the pause auto-end clock counts from here (hold_pause())
        self.pause_held = False                     # the last tick held that clock (a robot op was running)
        self.t_phase = now
        self.scorer: str | None = None              # team credited with the last goal (celebrate)
        self.cel: dict[str, dict] = {}              # celebrate: per robot {"stage", "t"}
        self.want: dict[str, tuple] = {}            # celebrate: per robot command (see command())
        self.out: dict[str, str] = {}               # robots the kickoff does not wait for {id: reason} (update())
        self.rng = rng or random.Random()
        self.p = {**FLOW_DEFAULTS, **(params or {})}
        self.fk: dict | None = None                 # the free kick (kept after it ends, for the UI)
        self.fb_due: str | None = None              # free-kick winner (its first kickoff: the ball nearer it)
        self.ball_spot = (0.0, 0.0)                 # kickoff ball spot: the centre, or nearer the free-kick winner
        # first-ball hold: never set any more (see _set), so always None. Its branches in command(), update() and
        # json(), _first_ball() and the FIRST_BALL_* constants are dormant; the ball spot above replaced it
        self.hold: dict | None = None               # first-ball hold while it runs (play only)
        kicker = self._fk_kicker(free_kick)
        if kicker:
            teams = {c.team: rid for rid, c in self.cfg.items()}
            goalie = "red" if kicker == "blue" else "blue"
            self.fk = {"kicker": kicker, "goalie": goalie, "krid": teams[kicker], "grid": teams[goalie],
                       "toss": free_kick == "toss"}
            self._set("free_kick", now)
        else:
            self._set("kickoff" if kickoff else "countdown", now)

    def _fk_kicker(self, free_kick: str | None) -> str | None:
        """Kicker team, or None: no free kick unless two robots of the two teams play."""
        teams = sorted({c.team for c in self.cfg.values()})
        if not free_kick or free_kick == "off" or len(self.cfg) != 2 or teams != ["blue", "red"]:
            return None
        if free_kick == "toss":
            return self.rng.choice(teams)
        return free_kick if free_kick in teams else None

    # ---- phase control ----------------------------------------------------------------
    def _set(self, phase: str, now: float) -> None:
        """Enter `phase` (also re-enter the same one): its timer starts at now, the ball-at-rest history and the
        per-phase state are cleared. Entering free_kick (re)starts the free kick at its walk."""
        self.phase, self.t_phase = phase, now
        self._ball.clear()
        self.ball_ok = False
        if phase == "kickoff":
            self.in_pos = {}
        if phase == "celebrate":
            self.cel, self.want = {}, {}
        if phase == "free_kick":
            self._fk_begin(now)
        self.hold = None                # (first-ball hold: replaced by the ball spot nearer the winner, Dec 3)
        if phase == "play":             # the first kickoff after the free kick is over: later kickoffs use the centre
            self.ball_spot, self.fb_due = (0.0, 0.0), None

    def pause(self, now: float, why: str = "") -> bool:
        """Pause from any phase (robots hold zero, the clock stops): the operator's Pause, and App._pause_match for
        STOP, E-STOP, a robot down, a lost link or camera. False (nothing changes) when already paused or at full
        time. Starts the pause_end_s auto-end clock."""
        if self.phase in ("paused", "full_time"):
            return False
        self.paused_from = self.phase
        self.pause_why, self.t_pause, self.pause_held = why or "paused", now, False
        self._set("paused", now)
        return True

    def hold_pause(self, now: float) -> None:
        """Paused and the operator is busy (a Get up / Ready runs): the auto-end clock starts again from now."""
        if self.phase == "paused":
            self.t_pause, self.pause_held = now, True

    def pause_end_left(self, now: float, p: dict) -> float | None:
        """Seconds until a paused match ends by itself (0.0 = due); None when not paused."""
        return max(0.0, p["pause_end_s"] - (now - self.t_pause)) if self.phase == "paused" else None

    def resume(self, now: float) -> bool:
        """Leave the pause; False when not paused. Never straight into play: a pause from play or countdown resumes
        with a full countdown. Any other phase is entered again from its start (its timer and ball gate restart),
        except a free kick that has its result or lost one of its two robots: that one goes to the kickoff."""
        if self.phase != "paused":
            return False
        fk = self.fk
        if self.paused_from == "free_kick" and fk and (fk["result"] or not {fk["krid"], fk["grid"]} <= set(self.cfg)):
            self._fk_end(now)    # over, or Who plays left one robot: the kickoff (the winner, if any, keeps its ball)
        else:            # a free kick with no result starts again at its walk, with a new kick id
            self._set("countdown" if self.paused_from in ("play", "countdown") else self.paused_from, now)
        return True

    def reposition(self, now: float) -> bool:
        """Robots walk back to their kickoff spots. Refused while paused (a pause is only left by Resume, with its
        countdown: Reset used to send a paused match straight into the kickoff walk) and at full time."""
        if self.phase in ("paused", "full_time"):
            return False
        if self.phase == "free_kick" and self.fk["result"]:
            self.fb_due = self.fk["winner"]
        self._set("kickoff", now)
        return True

    def force_start(self, now: float) -> bool:
        """Operator: start now without waiting for positions / the ball (free kick: without the ball gate)."""
        if self.phase in ("kickoff", "restart"):
            self._set("countdown", now)
            return True
        if self.phase == "free_kick" and self.fk["stage"] == "place":   # KICK: fire now (no countdown)
            self._fk_stage("kick", now)
            self.fk.update(t_sent=now, b0=None)
            return True
        return False

    def end_free_kick(self, now: float) -> bool:
        """Operator END FREE KICK: straight to the kickoff, from any free-kick stage. The first ball goes to the
        result so far (goal: the kicker; saved / missed: the goalie; none yet: nobody); a running kick is aborted."""
        if self.phase != "free_kick" or not self.fk:
            return False
        self._fk_end(now)
        return True

    def spot(self, rid: str) -> tuple[float, float, float]:
        """Kickoff spot (x, y, yaw) of a playing robot, from the live kickoff_x_frac."""
        return kickoff_spot(self.cfg[rid].team, self.field, self.frac)

    frac = FLOW_DEFAULTS["kickoff_x_frac"]      # class default until the first update() copies the live param

    def command(self, rid: str) -> tuple[str, object]:
        """("stop", tag) | ("goto", (x, y, yaw[, vmax])) | ("brain", role_mode) | ("app", Cmd) for a playing robot.
        In the free kick also ("kick", {id, side, fire}) for the kicker (_fk_command). A robot that is not playing
        gets ("stop", "benched"). Reads state only: App may call it more than once a tick."""
        if rid not in self.cfg:
            return "stop", "benched"
        ph = self.phase
        if ph == "kickoff":
            return "goto", (*self.spot(rid), WALK_VX)
        if ph == "celebrate":
            return self.want.get(rid, ("stop", "celebrate"))
        if ph == "free_kick" and self.fk:
            return self._fk_command(rid)
        if ph == "play":
            if self.hold and rid == self.hold["lrid"]:
                return "stop", "first_ball"
            if self.hold and rid == self.hold["wrid"] and self.roles.get(rid, "auto") == "auto":
                return "brain", "attack"    # the winner goes for the ball (the Coach could make it the keeper)
            return "brain", self.roles.get(rid, "auto")
        return "stop", {"countdown": "countdown", "goal": "goal", "restart": "wait_ball",
                        "paused": "paused", "full_time": "full_time"}.get(ph, "idle")

    # ---- per tick -------------------------------------------------------------------------
    def _ball_at_rest(self, world: World | None, now: float, p: dict, centre: bool) -> bool:
        """True once the ball has stayed within ball_rest_m of where it is now for ball_settle_s. It must be seen
        (at most 0.4 s old) and a ball radius inside the field; centre=True: also within ball_centre_tol_m of
        self.ball_spot. Any miss empties the history, so the wait starts again. Call it once per tick (it appends)."""
        b = world.ball if world else None
        f = self.field
        if (b is None or now - b.t > 0.4 or abs(b.x) > f.length / 2 - f.ball_radius
                or abs(b.y) > f.width / 2 - f.ball_radius
                or (centre and math.hypot(b.x - self.ball_spot[0], b.y - self.ball_spot[1]) > p["ball_centre_tol_m"])):
            self._ball.clear()
            return False
        self._ball.append((now, b.x, b.y))
        while math.hypot(self._ball[0][1] - b.x, self._ball[0][2] - b.y) > p["ball_rest_m"]:
            self._ball.popleft()
        return now - self._ball[0][0] >= p["ball_settle_s"]

    def update(self, now: float, dt: float, world: World | None, debug: dict, goals: list[str],
               params: dict, out: dict | None = None, kicks: dict | None = None) -> list[str]:
        """Advance the flow. Returns event names: "goal:<team>", "play", "full_time", "free_kick:<result>".
        `out` {robot: reason}: playing robots that cannot reach their spot (halted, link-dead, not seen): the
        kickoff does not wait, and a free kick is abandoned. `kicks` {robot: latest kick status dict or None}.
        dt = seconds since the last tick (added to the clock in play). debug = {robot: brain debug dict}; its "done"
        is the goto-arrived flag. goals = teams the referee credited a goal to this tick. params = the live params:
        must carry match_s (not in FLOW_DEFAULTS). Also "pause_timeout", every tick once a pause is overdue."""
        self.out = dict(out or {})
        p = self.p = {**FLOW_DEFAULTS, **params}
        self.frac = p["kickoff_x_frac"]
        out = []
        ph, el = self.phase, now - self.t_phase
        if ph == "play" and self.hold:
            self._first_ball(now, world)
        if ph == "free_kick" and self.fk:
            out += self._free_kick(now, world, debug, goals, p, kicks or {})
        elif ph == "play":
            out += self._count(goals)
            if goals:
                self.scorer = goals[-1]
                # celebrate only a goal by a playing robot's team (a human scoring vs one robot: plain goal pause)
                party = p.get("celebrate_style", "none") != "none" and any(
                    c.team == self.scorer for c in self.cfg.values())
                self._set("celebrate" if party else "goal", now)
                return out
            self.clock += dt
            if self.clock >= p["match_s"]:
                self._set("full_time", now)
                out.append("full_time")
        elif ph == "goal":
            if el >= p["goal_pause_s"]:
                self._set(self._after_goal(p), now)
        elif ph == "celebrate":
            if self._celebrate(now, world, p):
                self._set(self._after_goal(p), now)
        elif ph == "kickoff":
            for rid in self.cfg:
                self.in_pos[rid] = bool((debug.get(rid) or {}).get("done")) or rid in self.out
            self.ball_ok = self._ball_at_rest(world, now, p, centre=True)
            if self.ball_ok and all(self.in_pos.values()):
                self._set("countdown", now)
        elif ph == "restart":
            self.ball_ok = self._ball_at_rest(world, now, p, centre=False)
            if self.ball_ok:
                self._set("countdown", now)
        elif ph == "countdown":
            if el >= p["countdown_s"]:
                self._set("play", now)
                out.append("play")
        elif ph == "paused":
            if goals and self.paused_from == "play":
                # the ball rolled in after a pause from play (Space, P, a fall): the goal counts, and Resume goes on
                # from the after-goal step (a kickoff walk or a ball-at-rest restart), not straight back into play
                out += self._count(goals)
                self.scorer, self.paused_from = goals[-1], self._after_goal(p)
            if self.pause_end_left(now, p) <= 0.0:
                out.append("pause_timeout")    # the app ends the match (one event per tick until it does)
        return out

    def _count(self, goals: list[str]) -> list[str]:
        """Add the goals to the score and the goal log; returns their "goal:<team>" events."""
        for team in goals:
            self.score[team] += 1
            self.goals.append({"team": team, "clock": round(self.clock, 1), "n": len(self.goals) + 1})
        return [f"goal:{team}" for team in goals]

    def _after_goal(self, p: dict) -> str:
        """The phase that follows a goal, by restart_mode: "kickoff" (walk to the spots) or "restart" (ball at rest)."""
        return "kickoff" if p.get("restart_mode", self.restart_mode) == "kickoff" else "restart"

    def _celebrate(self, now: float, world: World | None, p: dict) -> bool:
        """Fill self.want for the celebrate phase; True when it is over. The scorer first steps back inside the
        field shrunk by the fence margin (if it is not already), then spins or wiggles on the spot for
        celebrate_s. The other robot holds still or walks to its kickoff spot."""
        f, m, style = self.field, show_margin(p), p.get("celebrate_style", "spin")
        hx, hy = f.length / 2 - m, f.width / 2 - m
        done = True
        for rid, cfg in self.cfg.items():
            mine = cfg.team == self.scorer
            st = self.cel.setdefault(rid, {"stage": "in" if mine else p.get("celebrate_other", "still"), "t": now})
            o = world.robots.get(rid) if world else None
            pose = o.pose if o is not None and now - o.t <= 0.6 else None
            if not mine:
                self.want[rid] = (("goto", (*self.spot(rid), WALK_VX))
                                  if st["stage"] == "walk" else ("stop", "goal"))
                continue
            if st["stage"] == "in":
                inside = pose is not None and abs(pose.x) <= hx - CEL_SLACK_M and abs(pose.y) <= hy - CEL_SLACK_M
                if inside or now - st["t"] > CEL_STEP_IN_S:
                    st.update(stage="party", t=now)
                else:
                    done = False
                    self.want[rid] = ("stop", "celebrate") if pose is None else \
                        ("goto", (_clamp(pose.x, -hx + 0.15, hx - 0.15), _clamp(pose.y, -hy + 0.15, hy - 0.15), None, WALK_VX))
                    continue
            if st["stage"] == "party":
                t = now - st["t"]
                if t < p["celebrate_s"]:
                    sign = 1.0 if style == "spin" or int(t / CEL_WIGGLE_S) % 2 == 0 else -1.0
                    self.want[rid] = ("app", Cmd(0.0, 0.0, sign * p["celebrate_wz"], "celebrate"))
                    done = False
                    continue
                st["stage"] = "done"
            self.want[rid] = ("stop", "celebrate")
        return done or now - self.t_phase > p["celebrate_s"] + CEL_STEP_IN_S + 1.0

    # ---- free kick -------------------------------------------------------------------------
    def _fk_begin(self, now: float) -> None:
        """(Re)start the free kick at its walk: a new kick id, a new aim side, the spots from the live params."""
        fk, f, p = self.fk, self.field, self.p
        foot = p.get("free_kick_foot") if p.get("free_kick_foot") in PAW else "right"
        s = 1.0 if fk["goalie"] == "red" else -1.0          # the goalie's goal is east (red) or west (blue)
        xg = s * f.length / 2
        bx, by = xg - s * p["free_kick_dist_m"], 0.0
        # the aim side: drawn at random, or the kicker's own left / right (blue faces east: left = +y)
        side = p.get("free_kick_aim_side", "foot")
        side = foot if side == "foot" else side
        a = self.rng.choice((-1.0, 1.0)) if side not in ("left", "right") else (1.0 if side == "left" else -1.0) * s
        ay = a * p["free_kick_aim_m"]
        psi = math.atan2(ay - by, xg - bx)
        px, py = PAW[foot]
        c, sn = math.cos(psi), math.sin(psi)
        # the goalie's start: on the goal line, away from the aim side, its back to the aim (it must turn or back up)
        gy = (-1.0 if ay > 0 else 1.0) * p["free_kick_keeper_y_m"]
        keeper = (xg - s * p["free_kick_keeper_dist_m"], gy, math.pi / 2 if gy >= 0 else -math.pi / 2)
        # self.fk fields. kicker / goalie: teams; krid / grid: their robot ids; toss: drawn by coin (all from __init__).
        #   stage, t   walk | place | kick | result, and when it began
        #   id         kick id sent to the bridge (8 hex digits); a new one per (re)start and per re-arm
        #   foot, aim_y, spot, ball, keeper   kicking paw; aim y on the goal line; the kicker's standing pose (its paw
        #              over the ball spot, facing the aim); the nominal ball spot; the goalie's start pose
        #   target, ball_off_m   paw target from the kicker's live pose (place stage); ball centre to it, m or None
        #   kick       latest bridge status of this id {phase, why}, None before the first
        #   arm, arm_after, rearms   place: ask for the kick pose (fire False); when to start asking (None: not in
        #              place yet, or no more arming); arm attempts that ended so far
        #   keeper_set the goalie reached its start pose (it holds still from then on)
        #   t_sent, b0, t_move, t_seen, t_done, min_depth, near   kick stage, for _fk_judge: KICK pressed; the ball
        #              where first seen after it; ball first moved; ball last seen; kick status first "done"; the ball's
        #              smallest distance from the goalie's goal line since it moved; the goalie came close to the ball
        #   result, winner, why   goal | saved | missed | unclear | failed | abandoned (None: not yet); the team that
        #              gets the first ball (None: nobody); the reason in words
        #   asking     result stage: keep sending the kick request (the kick is still running; dropping it = abort)
        #   ball_m     free_kick_ball_m when the free kick began (_fk_end)
        #   b_rest     where the ball lay when the place gate was last met (written only)
        fk.update(stage="walk", t=now, id=f"{self.rng.getrandbits(32):08x}", foot=foot, aim_y=ay,
                  spot=(bx - (c * px - sn * py), by - (sn * px + c * py), psi), ball=(bx, by), target=(bx, by),
                  ball_off_m=None, kick=None, result=None, winner=None, why=None, asking=False, b0=None, b_rest=None,
                  t_sent=None, t_move=None, t_seen=None, t_done=None, min_depth=None, near=False,
                  ball_m=p["free_kick_ball_m"], keeper=keeper, keeper_set=False, arm=False, arm_after=None, rearms=0)

    def _fk_stage(self, stage: str, now: float) -> None:
        """Enter a free-kick stage: its timer starts at now, the ball-at-rest history is cleared."""
        self.fk.update(stage=stage, t=now)
        self._ball.clear()
        self.ball_ok = False

    def _fk_command(self, rid: str) -> tuple[str, object]:
        """command() for the two robots of the free kick.
        Kicker: walk = goto its spot; place = still, then (armed) the kick request with fire False: the robot goes
        into the kick pose and holds it; kick = the request with fire True; result = the same request while the kick
        still runs, then still. A kick request means zero motion from the laptop: the robot's kick controller moves it.
        Goalie: goto its start pose, then zero from when it gets there (or from the KICK) until the ball has moved;
        then the brain defends; zero again in the result stage."""
        fk, st = self.fk, self.fk["stage"]
        if rid != fk["krid"]:
            if st == "result":
                return "stop", "fk_result"
            if fk["t_move"] is not None:   # the ball is kicked: now it goes for it (slow and late, app.py)
                return "brain", "defend"
            if fk.get("keeper_set") or st == "kick":
                return "stop", "fk_keeper"     # still on its spot: zero until the ball moves (no heading touch-ups)
            return "goto", (*fk["keeper"], WALK_VX)
        if st == "walk":
            return "goto", (*fk["spot"], WALK_VX)
        if st == "place" and fk["arm"]:   # in the kick pose while the ball is placed: KICK only fires the clip
            return "kick", {"id": fk["id"], "side": fk["foot"], "fire": False}
        if st == "kick" or (st == "result" and fk["asking"]):
            # the result stage keeps asking for the same id while the kick runs: a dropped request means abort
            return "kick", {"id": fk["id"], "side": fk["foot"], "fire": True}
        return "stop", "fk_place" if st == "place" else "fk_result"

    def _paw_target(self, world: World | None, now: float) -> tuple[float, float] | None:
        """Where the ball centre goes, from the kicker's live pose (None when the pose is older than 0.6 s)."""
        o = world.robots.get(self.fk["krid"]) if world else None
        if o is None or now - o.t > 0.6:
            return None
        px, py = PAW[self.fk["foot"]]
        c, s = math.cos(o.pose.yaw), math.sin(o.pose.yaw)
        return o.pose.x + c * px - s * py, o.pose.y + s * px + c * py

    def _free_kick(self, now: float, world: World | None, debug: dict, goals: list[str], p: dict,
                   kicks: dict) -> list[str]:
        """One tick of the free-kick phase. Returns ["free_kick:<result>"] when a result is decided or changed, else [].
        walk: until the kicker's goto says done. place: FK_ARM_DELAY_S later the kick pose is asked for (arm); the
        ball gate (at rest within free_kick_place_tol_m of the paw target) only sets ball_ok for the screen, the
        stage ends with force_start() (KICK). kick: a referee goal for the kicker's team is the goal, anything else
        is _fk_judge's. result: stays until end_free_kick() (or Resume / reposition). Before the result, a robot in
        self.out for any reason but "rejoining" ends it as abandoned. A kick status counts only when it carries the
        current kick id."""
        fk, st = self.fk, self.fk["stage"]
        k = kicks.get(fk["krid"])
        if isinstance(k, dict) and k.get("id") == fk["id"]:
            fk["kick"] = {"phase": k.get("phase"), "why": k.get("why")}
        b = world.ball if world else None
        fresh = b if b is not None and now - b.t <= 0.4 else None
        if st == "result":
            if fk["kicker"] in goals and fk["result"] in ("saved", "missed", "unclear"):   # a late roll-in
                return self._fk_result(now, "goal", fk["kicker"], "goal")
            fk["asking"] = fk["asking"] and not self._kick_over()
            return []          # the result stays until the operator presses END FREE KICK (no time limit)
        # "rejoining" is the 2 s zero hold after a Get up / Ready (Resume right after it is the normal path): wait it out
        gone = [r for r in (fk["krid"], fk["grid"]) if r in self.out and self.out[r] != "rejoining"]
        if gone:
            return self._fk_result(now, "abandoned", None, f"{name(gone[0])}: {self.out[gone[0]]}")
        if st in ("walk", "place") and (debug.get(fk["grid"]) or {}).get("done"):
            fk["keeper_set"] = True    # the goalie reached its start spot: it holds still from now on
        if st == "walk":
            if (debug.get(fk["krid"]) or {}).get("done"):
                self._fk_stage("place", now)
                fk["arm_after"] = now + FK_ARM_DELAY_S
        elif st == "place":
            ph = (fk["kick"] or {}).get("phase")
            if not fk["arm"] and fk["arm_after"] is not None and now >= fk["arm_after"]:
                fk["arm"] = True
            elif fk["arm"] and ph in KICK_TERMINAL:   # arming refused / failed / ended: a new id, and try again
                again = fk["rearms"] < FK_REARM_MAX   # ...FK_REARM_MAX times; then KICK does the whole kick
                fk["why"] = (f"arming {ph}: {(fk['kick'] or {}).get('why')}; "
                             + ("trying again" if again else "no more tries, KICK does the whole kick (~7 s)"))
                fk.update(id=f"{self.rng.getrandbits(32):08x}", kick=None, arm=False,
                          arm_after=now + FK_ARM_DELAY_S if again else None, rearms=fk["rearms"] + 1)
            tgt = self._paw_target(world, now)
            if tgt is not None:
                fk["target"] = tgt
            off = math.hypot(fresh.x - tgt[0], fresh.y - tgt[1]) if fresh and tgt else None
            fk["ball_off_m"] = None if off is None else round(off, 3)
            rest = self._ball_at_rest(world, now, p, centre=False)
            self.ball_ok = rest and off is not None and off <= p["free_kick_place_tol_m"]
            if self.ball_ok:   # shown only: the operator presses KICK (no time limit, owner Dec 3)
                fk["b_rest"] = (fresh.x, fresh.y)
        elif st == "kick":
            if fk["kicker"] in goals:
                return self._fk_result(now, "goal", fk["kicker"], "goal")
            return self._fk_judge(now, world, fresh, p)
        return []

    def _kick_over(self) -> bool:
        """True when the current kick id is not running on the robot: no status for it yet, or a terminal phase."""
        k = self.fk["kick"]
        return k is None or k.get("phase") in KICK_TERMINAL

    def _fk_judge(self, now: float, world: World | None, b, p: dict) -> list[str]:
        """Kick stage, no goal yet: judge from the ball and the kick status. The result event, or []."""
        fk, f = self.fk, self.field
        s = 1.0 if fk["goalie"] == "red" else -1.0
        depth = None
        if b is not None:
            fk["t_seen"] = now
            depth = f.length / 2 - s * b.x
            if fk["b0"] is None and fk["t_move"] is None:
                fk["b0"] = (b.x, b.y)
            if fk["t_move"] is None and (math.hypot(b.x - fk["b0"][0], b.y - fk["b0"][1]) > FK_MOVED_M
                                         or math.hypot(b.vx, b.vy) >= FK_MOVED_V):
                fk["t_move"], fk["min_depth"] = now, depth
                self._ball.clear()
            if fk["t_move"] is not None:
                fk["min_depth"] = min(fk["min_depth"], depth)
                g = world.robots.get(fk["grid"]) if world else None
                if g is not None and now - g.t <= 0.6 and math.hypot(g.pose.x - b.x, g.pose.y - b.y) <= (
                        f.robot_radius + f.ball_radius + FK_NEAR_M):
                    fk["near"] = True
        ph = (fk["kick"] or {}).get("phase")
        if ph == "done" and fk["t_done"] is None:
            fk["t_done"] = now
        unseen = now - (fk["t_seen"] if fk["t_seen"] is not None else fk["t_sent"]) > FK_UNSEEN_S
        no_goal = "saved" if fk["near"] else "missed"
        if fk["t_move"] is not None:     # the ball moved: from here the ball alone decides, not the kick status
            if unseen:
                return self._fk_result(now, "unclear", None, "ball not seen after the kick")
            if b is None:
                return []
            if self._ball_at_rest(world, now, p, centre=False):
                return self._fk_result(now, no_goal, fk["goalie"], "ball stopped outside the goal")
            if depth > fk["min_depth"] + FK_BACK_M:
                return self._fk_result(now, no_goal, fk["goalie"], "ball came back out")
            if now - fk["t_move"] >= FK_JUDGE_S:
                return self._fk_result(now, no_goal, fk["goalie"], f"no goal in {FK_JUDGE_S:g} s")
            return []
        el = now - fk["t_sent"]          # the ball has not moved yet: the kick status and the time-outs decide
        if ph in ("refused", "failed", "aborted"):
            return self._fk_result(now, "failed", None, str((fk["kick"] or {}).get("why") or f"kick {ph}"))
        if fk["kick"] is None and el > FK_ACK_S:
            return self._fk_result(now, "failed", None, "no kick status from the robot")
        # only "done" proves the clip played: the bridge says "playing" when it asks for the clip, before it starts
        if fk["t_done"] is not None and now - fk["t_done"] >= 1.0:
            if unseen:
                return self._fk_result(now, "unclear", None, "ball not seen after the kick")
            return self._fk_result(now, "missed", fk["goalie"], "the kick did not move the ball")
        if el > FK_NO_KICK_S:
            return self._fk_result(now, "failed", None, "the kick never played")
        return []

    def _fk_result(self, now: float, result: str, winner: str | None, why: str) -> list[str]:
        """Record the result and enter the result stage (a result changed in that stage keeps its timer). winner =
        the team that gets the first ball, None = nobody. Returns the event for update()."""
        fk = self.fk
        fk.update(result=result, winner=winner, why=why)
        # a kick that happened keeps running to its end; a failed / abandoned one is aborted (the app's abort)
        fk["asking"] = result not in ("failed", "abandoned") and not self._kick_over()
        if fk["stage"] != "result":
            self._fk_stage("result", now)
        return [f"free_kick:{result}"]

    def _fk_end(self, now: float) -> None:
        """Leave the free kick for the kickoff walk. The winner so far (None: nobody, the centre spot) gets the ball
        spot ball_m toward its own side for this one kickoff. The kick request stops with the phase, so App aborts a
        kick that still runs."""
        self.fb_due = self.fk["winner"]
        if self.fb_due:     # the first kickoff: the ball nearer the winner (blue's side is west, x < 0)
            m = float(self.fk.get("ball_m", FLOW_DEFAULTS["free_kick_ball_m"]))
            self.ball_spot = (-m if self.fb_due == "blue" else m, 0.0)
        self._set("kickoff", now)

    def _first_ball(self, now: float, world: World | None) -> None:
        """Release the first-ball hold: the winner touches the ball, the ball moves, or FIRST_BALL_HOLD_S."""
        h, f = self.hold, self.field
        b = world.ball if world else None
        b = b if b is not None and now - b.t <= 0.4 else None
        if b is not None and h["b0"] is None:
            h["b0"] = (b.x, b.y)
        w = world.robots.get(h["wrid"]) if world else None
        touch = b is not None and w is not None and now - w.t <= 0.6 and math.hypot(w.pose.x - b.x, w.pose.y - b.y) <= (
            f.robot_radius + f.ball_radius + FIRST_BALL_NEAR_M)
        moved = b is not None and math.hypot(b.x - h["b0"][0], b.y - h["b0"][1]) > FIRST_BALL_MOVED_M
        if touch or moved or now - h["t0"] >= FIRST_BALL_HOLD_S:
            self.hold = None

    def waiting(self) -> list[str]:
        """What the flow is waiting for, in plain words."""
        if self.phase == "free_kick" and self.fk:
            fk, k = self.fk, name(self.fk["kicker"])
            if fk["stage"] == "walk":
                return [f"{k} to the free-kick spot"]
            if fk["stage"] == "place":
                off = fk["ball_off_m"]
                return [f"ball at {k}'s {fk['foot']} paw" + ("" if off is None else f" ({off * 100:.0f} cm off)")
                        + ", then KICK"]
            return ["kick"] if fk["stage"] == "kick" else []
        if self.phase == "kickoff":
            w = [f"{name(r)} to its spot" for r, ok in self.in_pos.items() if not ok]
            spot = "ball at the centre spot" if self.ball_spot == (0.0, 0.0) else \
                f"ball {abs(self.ball_spot[0]) * 100:.0f} cm toward {name(self.fb_due or '')}".rstrip()
            return w + ([] if self.ball_ok else [spot])
        if self.phase == "restart":
            return [] if self.ball_ok else ["ball placed and still"]
        return []

    def _fk_json(self) -> dict | None:
        """The free kick for /state (None: this match has none). Kept after the free kick ended."""
        fk = self.fk
        if fk is None:
            return None
        r = lambda v: round(v, 3)   # noqa: E731
        return {"stage": fk["stage"], "kicker": fk["kicker"], "goalie": fk["goalie"], "foot": fk["foot"],
                "aim_y": r(fk["aim_y"]), "spot": [r(v) for v in fk["spot"]], "ball_target": [r(v) for v in fk["target"]],
                "ball_off_m": fk["ball_off_m"], "kick": dict(fk["kick"]) if fk["kick"] else None,
                "result": fk["result"], "winner": fk["winner"], "why": fk["why"], "arm": fk["arm"]}

    def json(self, now: float, params: dict) -> dict:
        """The flow for /state "flow" (Play screen, fc.ctl) and, at the end of the run, App.last_match. Times in
        seconds; the *_left values count down. params = the live params (must carry match_s)."""
        p = {**FLOW_DEFAULTS, **params}
        el = now - self.t_phase
        pl = self.pause_end_left(now, p)
        cd = el if self.phase == "countdown" else None
        return {"phase": self.phase, "phase_s": round(el, 2), "paused_from": self.paused_from,
                "pause_why": self.pause_why if self.phase == "paused" else None,
                "pause_end_left": None if pl is None else round(pl, 1), "pause_end_s": p["pause_end_s"],
                "pause_held": self.pause_held if self.phase == "paused" else None,
                "clock": round(self.clock, 2), "clock_left": round(max(0.0, p["match_s"] - self.clock), 2),
                "match_s": p["match_s"], "score": dict(self.score), "touches": self.touches,
                "goals": self.goals[-10:], "roles": dict(self.roles), "playing": list(self.cfg),
                "in_pos": dict(self.in_pos), "ball_ok": self.ball_ok, "waiting": self.waiting(), "out": dict(self.out),
                "countdown_left": round(max(0.0, p["countdown_s"] - cd), 2) if cd is not None else None,
                "goal_left": round(max(0.0, p["goal_pause_s"] - el), 2) if self.phase == "goal" else None,
                "restart_mode": p.get("restart_mode", self.restart_mode), "scorer": self.scorer,
                "celebrate": {rid: c["stage"] for rid, c in self.cel.items()} if self.phase == "celebrate" else None,
                "free_kick": self._fk_json(),
                "ball_spot": [round(v, 3) for v in self.ball_spot],
                "first_ball": {"winner": self.hold["winner"], "loser": self.hold["loser"],
                               "left_s": round(max(0.0, FIRST_BALL_HOLD_S - (now - self.hold["t0"])), 1)}
                if self.hold else None}


# AutoPlay knobs (m, m/s, s). AutoPlay(**opts) overrides any of them by name (the app passes reset_vx).
AUTO_DEFAULTS = {
    "reset_vx": 0.15,        # walking speed while bringing the ball back (slow, controlled push)
    "stage_gap_m": 0.12,     # stand this surface gap behind the ball before pushing it
    "centre_tol_m": 0.15,    # ball this close to the centre spot = back at the centre
    "backoff_m": 0.40,       # then back off to this surface gap before attacking again
    "backoff_vx": 0.12,
    "line_lat_m": 0.09,      # pushing: ball this far off the robot's push line -> line up again
    "edge_m": 0.12,          # staging points stay this far inside the field (the brain's field_margin)
    "lost_s": 1.0,           # ball older than this = not seen
    "out_s": 4.0,            # ball in a goal / off the field / not seen this long -> "please roll it out"
    "goal_pause_s": 2.0,     # after a goal: stand still while the ball settles
    "countdown_s": 1.5,      # still before each attack
    "settle_s": 0.8,         # ball at rest = within rest_m this long
    "settle_max_s": 4.0,     # ...or give up waiting for rest after this
    "rest_m": 0.04,
    "attack_max_s": 90.0,    # no goal by then: bring the ball back and start again
    "reset_max_s": 60.0,     # ball not at the centre by then: attack from where it is
}
FAR_VX = 9.9                              # goto speed cap meaning "the live max_vx" (the app takes the smaller)
AUTO_RESETS = ("centre", "none")          # after a goal: dribble the ball to the centre spot | attack from where it is
AUTO_AFTER_ROLL = ("centre", "attack")    # ball rolled out of a goal by a person: to the centre first | attack at once
# autoplay phase -> plain words (Play screen, ctl)
AUTO_WORDS = {"countdown": "get ready", "attack": "attacking", "goal": "goal!", "settle": "waiting for the ball to stop",
              "stage": "lining up behind the ball", "push": "bringing the ball to the centre",
              "backoff": "backing off", "wait_ball": "waiting for the ball"}


def _unit(x: float, y: float) -> tuple[float, float]:
    """Unit vector along (x, y); (1, 0) for a zero vector."""
    d = math.hypot(x, y)
    return (x / d, y / d) if d > 1e-9 else (1.0, 0.0)


def _median(v: list[float]) -> float | None:
    """Median of v, None when it is empty."""
    s = sorted(v)
    n = len(s)
    return None if not n else s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


class AutoPlay:
    """Hands-off solo demo loop for one robot: attack -> goal -> bring the ball back -> attack ...

        countdown -> attack --goal--> goal (still) -> settle --ball at the centre--> backoff -> countdown
                                                       |                  ^
                                                       +--> stage -> push +   (dribble to the centre, slowly)
        ball in a goal / off the field / not seen (any reset phase) -> wait_ball ("please roll it out" after out_s,
        no time-out) -> settle (or straight to countdown with after_roll=attack)

    Pure logic: update() advances the phases from the World and the goal events; `want` is what the robot does
    now: ("attack", team) = the brain attacks the goal that `team` attacks; ("goto", (x, y, yaw, vmax)) = the
    brain's goto; ("app", Cmd) = an app-made command (back off); ("stop", tag) = hold still. The app turns it
    into brain params, so this needs no new brain capability. With alternate, each cycle attacks the goal away
    from the one just scored on: the robot finishes the reset behind the ball facing that goal (no walk round).
    """

    def __init__(self, cfg: RobotCfg, field: Field, now: float, minutes: float = 10.0, alternate: bool = True,
                 reset: str = "centre", after_roll: str = "centre", **opts):
        """minutes: the run is over ("done") after this long, 0 = no limit. alternate: see the class notes; off = every
        attack at the robot's own attack goal. reset: one of AUTO_RESETS. after_roll: one of AUTO_AFTER_ROLL.
        opts: AUTO_DEFAULTS overrides by name; other keys are ignored."""
        self.rid, self.home = cfg.id, cfg.team
        self.f = field
        self.p = {**AUTO_DEFAULTS, **{k: v for k, v in opts.items() if k in AUTO_DEFAULTS}}
        self.minutes, self.alternate, self.reset, self.after_roll = minutes, alternate, reset, after_roll
        self.t0 = now
        self.team = cfg.team          # whose attack goal this cycle targets (blue attacks east, +x)
        self.next_team = cfg.team     # ...and the next cycle's (set at each goal)
        self.cycles: list[dict] = []  # finished cycles (_cycle): one attack and the reset after it
        self.cur: dict = {"wait_s": 0.0, "interventions": 0, "how": "start"}     # the cycle being built
        self.interventions = self.attack_timeouts = 0
        self.unreachable = 0          # stagings in a row that found no reachable point behind the ball
        self.banner: dict | None = None
        self.u: tuple[float, float] | None = None     # push direction (frozen during a push)
        self.side = 0.0                               # staging: which side of the ball to walk round
        self.wait_t: float | None = None              # wait_ball: since when
        self.wait_why = ""
        self.out_long = False                         # the "please roll it out" banner has been shown
        self.reset_t: float | None = None             # start of the current dribble (reset_max_s)
        self.stuck_at: tuple[float, float] = (0.0, 0.0)   # where the ball was when the robot gave up on it
        self._rest: deque = deque()                   # ball-at-rest history: (now, x, y), cleared on every phase change
        self.want: tuple[str, object] = ("stop", "countdown")
        # phase: countdown | attack | goal | settle | stage | push | backoff | wait_ball (class notes; AUTO_WORDS)
        self.phase, self.t_phase = "", now
        self._set("countdown", now)

    # ---- helpers ----------------------------------------------------------------------------
    def _set(self, phase: str, now: float) -> None:
        """Enter a phase: its timer starts at now, the ball-at-rest history is cleared."""
        self.phase, self.t_phase = phase, now
        self._rest.clear()

    def att_sign(self, team: str | None = None) -> float:
        """+1.0 when `team` (default: this cycle's) attacks the east goal (+x), else -1.0."""
        return 1.0 if (team or self.team) == "blue" else -1.0

    def _ball(self, world: World | None, now: float):
        """The ball when it was seen within lost_s, else None."""
        b = world.ball if world else None
        return b if b is not None and now - b.t <= self.p["lost_s"] else None

    def _where(self, b) -> str:
        """field | goal_east | goal_west | off | unseen."""
        if b is None:
            return "unseen"
        hl, hw, gw = self.f.length / 2, self.f.width / 2, self.f.goal_width / 2
        if abs(b.x) > hl - 0.02 and abs(b.y) < gw + 0.05:
            return "goal_east" if b.x > 0 else "goal_west"
        if abs(b.x) > hl + 0.05 or abs(b.y) > hw + 0.05:
            return "off"
        return "field"

    def _at_rest(self, b, now: float) -> bool:
        """True once the ball has stayed within rest_m of where it is now for settle_s. No ball empties the history.
        Call it once per tick (it appends)."""
        if b is None:
            self._rest.clear()
            return False
        self._rest.append((now, b.x, b.y))
        while math.hypot(self._rest[0][1] - b.x, self._rest[0][2] - b.y) > self.p["rest_m"]:
            self._rest.popleft()
        return now - self._rest[0][0] >= self.p["settle_s"]

    def _contact(self) -> float:
        """Centre-to-centre distance at which the robot's footprint circle touches the ball, m."""
        return self.f.ball_radius + self.f.robot_radius

    def _inside(self, x: float, y: float) -> bool:
        """(x, y) is at least edge_m inside the field."""
        m = self.p["edge_m"]
        return abs(x) <= self.f.length / 2 - m and abs(y) <= self.f.width / 2 - m

    def _clamp(self, x: float, y: float) -> tuple[float, float]:
        """(x, y) pulled into the field shrunk by edge_m."""
        hx, hy = self.f.length / 2 - self.p["edge_m"], self.f.width / 2 - self.p["edge_m"]
        return max(-hx, min(hx, x)), max(-hy, min(hy, y))

    def push_dir(self, bx: float, by: float) -> tuple[float, float] | None:
        """Direction to push the ball toward the centre spot whose staging point is inside the field (the
        straight line first, then up to 75 deg either way: still toward the centre). None: no reachable point behind
        the ball (a ball on a wall, in a corner or on the goal line)."""
        u0 = _unit(-bx, -by)
        d = self._contact() + self.p["stage_gap_m"]
        for deg in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75):
            c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            u = (c * u0[0] - s * u0[1], s * u0[0] + c * u0[1])
            away = (abs(bx) > 0.1 and u[0] * bx > 0.02) or (abs(by) > 0.1 and u[1] * by > 0.02)
            if not away and self._inside(bx - u[0] * d, by - u[1] * d):   # never pushes it further out on an axis
                return u
        return None

    def centred(self, b, slack: float = 0.0) -> bool:
        """The ball is seen and within centre_tol_m (+ slack) of the centre spot."""
        return b is not None and math.hypot(b.x, b.y) <= self.p["centre_tol_m"] + slack

    def _start_attack_soon(self, now: float, how: str) -> None:
        """Go to the countdown before the next attack. how = how this reset ended, for the cycle log ("reset")."""
        self.cur["how"] = how
        self._set("countdown", now)

    def _wait(self, now: float, why: str) -> None:
        """Enter wait_ball (already there: the waiting-since time is kept) and note why: where the ball is
        (goal_east | goal_west | off | unseen)."""
        if self.phase != "wait_ball":
            self.wait_t, self.out_long = now, False
            self._set("wait_ball", now)
        self.wait_why = why

    # ---- per tick ---------------------------------------------------------------------------------
    def update(self, now: float, world: World | None, goals: list[str]) -> list[str]:
        """Advance. Returns events: "goal:<east|west>", "attack", "phase:<name>", "rolled", "done"."""
        out: list[str] = []
        before = self.phase
        p, b = self.p, self._ball(world, now)
        me = world.robots.get(self.rid) if world else None
        pose = me.pose if me is not None and now - me.t <= 0.6 else None
        where = self._where(b)
        el = now - self.t_phase
        self.banner = None
        if self.minutes and now - self.t0 >= self.minutes * 60:
            return ["done"]
        # Branch order matters: attack, goal and countdown run wherever the ball is; in every reset phase a ball out
        # of the field or unseen means wait_ball first; settle needs no robot pose; stage, push and backoff do.
        if self.phase == "attack":
            if goals:
                side = "east" if goals[0] == "blue" else "west"   # the referee names the team the goal counts for
                own = (side == "east") != (self.team == "blue")
                self.cur.update(goal=side, own=own, attack_s=round(el, 1), t_goal=now)
                self.next_team = ("red" if side == "east" else "blue") if self.alternate else self.home
                self.unreachable = 0
                out.append(f"goal:{side}")
                self._set("goal", now)
            elif el > p["attack_max_s"]:
                self.attack_timeouts += 1
                self.cur.update(goal=None, attack_s=round(el, 1), t_goal=now)
                self._set("settle", now)
            else:
                self.want = ("attack", self.team)
                if b is None:
                    self.banner = {"level": "warn", "text": "Ball not seen: robot holding still"}
        elif self.phase == "goal":
            self.want = ("stop", "goal")
            if el >= p["goal_pause_s"]:
                self._set("settle", now)
        elif self.phase == "countdown":
            self.want = ("stop", "countdown")
            if el >= p["countdown_s"]:
                self._begin_attack(now)
                out.append("attack")
        elif where != "field" and self.phase in ("settle", "stage", "push", "backoff", "wait_ball"):
            self.want = ("stop", "wait_ball")
            self._wait(now, where)
        elif self.phase == "wait_ball" and self.wait_why == "stuck" and not self._unstuck(b):
            self.want = ("stop", "wait_ball")
        elif self.phase == "wait_ball":    # the ball is back in the field
            if self.out_long:
                self.interventions += 1
                self.cur["interventions"] += 1
                out.append("rolled")
            self.cur["wait_s"] += now - (self.wait_t or now)
            self.wait_t = None
            self.reset_t = None
            if self.out_long and self.after_roll == "attack":
                self._start_attack_soon(now, "rolled")
            else:
                self._set("settle", now)
            self.want = ("stop", "wait_ball")
        elif self.phase == "settle":
            self.want = ("stop", "settle")
            if self._at_rest(b, now) or el > p["settle_max_s"]:
                self._after_settle(now, b, pose)
        elif pose is None:
            self.want = ("stop", "stale")
            self.banner = {"level": "warn", "text": "Robot not seen: waiting"}
        elif self.phase == "stage":
            self._stage(now, b, pose)
        elif self.phase == "push":
            self._push(now, b, pose)
        elif self.phase == "backoff":
            self._backoff(now, b, pose, el)
        if self.phase == "wait_ball":
            self._wait_banner(now)
        if self.phase != before:
            out.append(f"phase:{self.phase}")
        return out

    def _begin_attack(self, now: float) -> None:
        """Start an attack. The cycle that just ended (if any) goes to the log. The target is next_team's goal, or
        for this one attack force_team's (set when the ball could not be reached for a reset)."""
        c = self.cur
        team = c.pop("force_team", None) or self.next_team
        if "attack_s" in c:          # the previous attack ended (goal or time-out): its cycle is complete
            self.cycles.append(self._cycle(c, now))
        self.cur = {"wait_s": 0.0, "interventions": 0, "how": "", "team": team, "t_attack": now}
        self.team = team
        self.reset_t = None
        self.want = ("attack", team)
        self._set("attack", now)

    def _unstuck(self, b) -> bool:
        """A ball the robot gave up on counts as back once someone moved it or it became reachable."""
        return b is not None and (math.hypot(b.x - self.stuck_at[0], b.y - self.stuck_at[1]) > 0.25
                                  or self.push_dir(b.x, b.y) is not None)

    def _cycle(self, c: dict, now: float | None) -> dict:
        """One finished (or, with now=None, unfinished) cycle: its attack, the goal and the reset after it."""
        return {"n": len(self.cycles) + 1, "team": c.get("team"), "goal": c.get("goal"), "own": bool(c.get("own")),
                "attack_s": c.get("attack_s"),
                "reset_s": None if now is None or c.get("t_goal") is None else round(now - c["t_goal"], 1),
                "wait_s": round(c.get("wait_s", 0.0), 1), "interventions": c.get("interventions", 0),
                "reset": c.get("how") or None}

    def _after_settle(self, now: float, b, pose) -> None:
        """The ball is at rest (or settle_max_s passed): choose the next reset step. reset "none": attack from here.
        Ball at the centre: back off, then attack. reset_max_s used up: attack from here. No reachable point behind
        the ball: attack the nearer goal from where it is; the second time in a row, ask for help (wait_ball,
        "stuck"). Otherwise: stage."""
        if b is None:
            return
        if self.reset == "none":
            return self._start_attack_soon(now, "none")
        if self.centred(b, 0.05):    # a little slack here: no push-settle dithering at the tolerance
            return self._go_backoff(now, "centre")
        if self.reset_t is None:
            self.reset_t = now
        elif now - self.reset_t > self.p["reset_max_s"]:
            self.reset_t = None
            return self._start_attack_soon(now, "reset_timeout")
        if self.push_dir(b.x, b.y) is None:
            self.unreachable += 1
            if self.unreachable >= 2:       # the attack from there did not score either: ask for help
                self.unreachable = 0
                self.wait_t, self.out_long = now - self.p["out_s"], False
                self._set("wait_ball", now)
                self.wait_why, self.stuck_at = "stuck", (b.x, b.y)
                return
            # can't get behind it toward the centre (wall / goal mouth): attack the nearer goal from where it is
            self.cur["force_team"] = "blue" if b.x > 0 else "red"
            return self._start_attack_soon(now, "unreachable")
        self.side = 0.0
        self._set("stage", now)

    def _stage(self, now: float, b, pose) -> None:
        """Walk to the staging pose: stage_gap_m (surface gap) behind the ball on the push line, facing along it. Not
        behind the ball yet: round it on one side first (self.side, kept unless the robot is clearly on the other
        side). Within 8 cm and 12 deg of the pose: push. Ball centred: backoff. No push line any more, or
        reset_max_s over: back to settle, which decides."""
        u = self.push_dir(b.x, b.y)
        if self.centred(b):
            return self._go_backoff(now, "centre")
        if u is None or now - (self.reset_t or now) > self.p["reset_max_s"]:
            return self._set("settle", now)
        c = self._contact()
        n = (-u[1], u[0])
        rx, ry = pose.x - b.x, pose.y - b.y
        a, l = rx * u[0] + ry * u[1], rx * n[0] + ry * n[1]
        if not self.side or abs(l) > c + 0.25:
            self.side = 1.0 if l >= 0 else -1.0
        yaw = math.atan2(u[1], u[0])
        d = c + self.p["stage_gap_m"]
        vmax = FAR_VX if math.hypot(rx, ry) > c + 0.45 else self.p["reset_vx"] * 1.5   # slow only near the ball
        if a > -0.5 * c:      # not behind the ball yet: walk round it (beside it, then behind it), never through it
            off = c + 0.2
            fwd = max(0.0, min(a, c)) if abs(l) < c + 0.12 else -d
            tgt = self._clamp(b.x + n[0] * self.side * off + u[0] * fwd, b.y + n[1] * self.side * off + u[1] * fwd)
            self.want = ("goto", (tgt[0], tgt[1], None, vmax))
            return
        sx, sy = b.x - u[0] * d, b.y - u[1] * d
        self.want = ("goto", (sx, sy, yaw, vmax))
        if math.hypot(pose.x - sx, pose.y - sy) < 0.08 and abs(_wrap(pose.yaw - yaw)) < math.radians(12):
            self.u, self.unreachable = u, 0
            self._set("push", now)

    def _push(self, now: float, b, pose) -> None:
        """Walk the ball along the push line, at reset_vx, to the point of the line nearest the centre spot. Ball
        centred, that point reached or passed: settle (which decides what is next). Ball off the line or no longer
        just ahead of the robot: stage again."""
        # follow the ball -> centre line as the ball drifts; a staging rotated off it (wall) keeps its own line
        u = _unit(-b.x, -b.y)
        if self.u and u[0] * self.u[0] + u[1] * self.u[1] < math.cos(math.radians(20)):
            u = self.u
        n = (-u[1], u[0])
        c = self._contact()
        if self.centred(b):
            return self._set("settle", now)
        rx, ry = b.x - pose.x, b.y - pose.y
        ahead, lat = rx * u[0] + ry * u[1], rx * n[0] + ry * n[1]
        left = -(b.x * u[0] + b.y * u[1])            # how far the ball still is from the centre's foot point
        if abs(lat) > self.p["line_lat_m"] or ahead < 0.5 * c or ahead > c + 0.5:
            return self._set("stage", now)           # lost the ball off the line: line up again
        if left < 0.03:
            return self._set("settle", now)          # passed the point nearest the centre
        tx, ty = b.x + u[0] * (left - c), b.y + u[1] * (left - c)   # where the robot stands with the ball at the foot point
        self.want = ("goto", (tx, ty, math.atan2(u[1], u[0]), self.p["reset_vx"]))
        if math.hypot(pose.x - tx, pose.y - ty) < 0.05:
            self._set("settle", now)

    def _go_backoff(self, now: float, how: str) -> None:
        """The reset is done (how: for the cycle log): back off from the ball before the next attack."""
        self.cur["how"] = how
        self.reset_t = None
        self._set("backoff", now)

    def _backoff(self, now: float, b, pose, el: float) -> None:
        """Step straight away from the ball along the robot's own heading (backward when the ball is in front) at
        backoff_vx. Over when the surface gap is backoff_m, after 6 s, or when 0.2 m further would leave the field
        (edge_m): then the countdown."""
        if b is None:
            return
        gap = math.hypot(pose.x - b.x, pose.y - b.y) - self._contact()
        fwd = (b.x - pose.x) * math.cos(pose.yaw) + (b.y - pose.y) * math.sin(pose.yaw)
        sign = -1.0 if fwd >= 0 else 1.0             # step away from the ball: back if it is in front
        hx, hy = pose.x + sign * 0.2 * math.cos(pose.yaw), pose.y + sign * 0.2 * math.sin(pose.yaw)
        if gap >= self.p["backoff_m"] or el > 6.0 or not self._inside(hx, hy):
            self.want = ("stop", "backoff")
            return self._start_attack_soon(now, self.cur.get("how") or "centre")
        self.want = ("app", Cmd(sign * self.p["backoff_vx"], 0.0, 0.0, "ap_backoff"))

    def _wait_banner(self, now: float) -> None:
        """Banner for wait_ball: "Waiting for the ball" at first; after out_s the request to the person, by cause.
        out_long latches then: the ball coming back counts as an intervention (update())."""
        long = now - (self.wait_t or now) >= self.p["out_s"]
        self.out_long = self.out_long or long
        why = self.wait_why
        if not long:
            self.banner = {"level": "warn", "text": "Waiting for the ball…"}
        elif why.startswith("goal_"):
            self.banner = {"level": "bad", "text": f"Ball is in the {why[5:]} goal: please roll it out onto the field"}
        elif why == "off":
            self.banner = {"level": "bad", "text": "Ball is off the field: please roll it back onto the field"}
        elif why == "stuck":
            self.banner = {"level": "bad", "text": "Robot can't get the ball out: please roll it onto the field"}
        else:
            self.banner = {"level": "bad", "text": "Ball not seen: please put it on the field"}

    # ---- reporting ----------------------------------------------------------------------------------
    def summary(self, now: float) -> dict:
        """Totals for the run summary: goals, own goals, cycles, interventions, attack time-outs, the median attack
        time of the scoring cycles and the median reset time (s; None without data), and the last 50 cycles."""
        log = self.cycles + ([self._cycle(self.cur, None)] if "attack_s" in self.cur else [])
        goals = [c for c in log if c.get("goal")]
        att = [c["attack_s"] for c in goals if isinstance(c.get("attack_s"), (int, float))]
        res = [c["reset_s"] for c in log if isinstance(c.get("reset_s"), (int, float))]
        return {"goals": len([c for c in goals if not c["own"]]), "own_goals": len([c for c in goals if c["own"]]),
                "cycles": len(log), "interventions": self.interventions,
                "attack_timeouts": self.attack_timeouts,
                "time_per_goal_s": _median(att), "reset_s": _median(res),
                "time_s": round(now - self.t0, 1), "cycle_log": log[-50:],
                "alternate": self.alternate, "reset": self.reset, "after_roll": self.after_roll,
                "minutes": self.minutes}

    def json(self, now: float) -> dict:
        """/state "auto": summary() without the cycle log, plus the phase, its words, the goal attacked, the banner,
        the last cycle and the time left (s; None with no time limit)."""
        s = self.summary(now)
        last = s.pop("cycle_log")[-1:]
        return {**s, "phase": self.phase, "words": AUTO_WORDS.get(self.phase, self.phase),
                "phase_s": round(now - self.t_phase, 1), "attacking": self.team, "banner": self.banner,
                "last": last[0] if last else None,
                "left_s": round(max(0.0, self.minutes * 60 - (now - self.t0)), 0) if self.minutes else None}


def _wrap(a: float) -> float:
    """Angle wrapped to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


# Warm-up move table and containment limits (m, m/s, rad/s, s)
WARM = {
    "trot_v": 0.10, "trot_half_s": 0.6, "trot_s": 3.6,   # trot in place: tiny steps forward and back
    "circle_r": 0.20, "circle_v": 0.16,                   # one small circle (left)
    "shuffle_vy": 0.15, "shuffle_half_s": 0.8, "shuffle_s": 3.2,   # sideways shuffle, left and right
    "spin_wz": 1.4,                                       # one quick turn on the spot
    "home_max_s": 10.0,                                   # back to the kickoff spot (WALK_VX); give up after this
    "home_tol_m": 0.10, "home_yaw_deg": 12.0,
    "home_hold_s": 0.6,   # ...and on the spot this long (the camera pose lags ~0.3 s behind a turning robot)
    "leash_m": 0.50,      # a move that would take the robot further than this from its spot ends early
    "gap_m": 0.70,        # ...or closer than this to another robot
    "look_s": 0.4,        # containment looks this far ahead along the command
}
WARM_MOVES = ("trot", "circle", "shuffle", "spin")
WARM_WORDS = {"trot": "trotting in place", "circle": "small circle", "shuffle": "side shuffle", "spin": "quick spin",
              "home": "to its kickoff spot", "done": "ready at its kickoff spot"}


class Warmup:
    """Show warm-up for the playing robots while the owner talks: from its kickoff spot each robot loops
    trot in place -> small circle -> side shuffle -> quick spin -> back to the spot (facing the field).

    Pure logic like AutoPlay: update() advances per-robot steps from the World; want[rid] is ("app", Cmd) (an
    app-made command, smoothed by brain.shape), ("goto", (x, y, yaw, vmax)) (the brain's goto) or ("stop", tag).
    Containment: a move whose command, looked ahead look_s, would leave the field shrunk by the fence margin, go
    further than leash_m from the spot or closer than gap_m to another robot ends early and the robot walks back
    to its spot (counted in `recentres`). loops = 0 repeats until finish() (W again); then every robot walks to its
    spot and the warm-up is over ("done") once all are there.
    """

    def __init__(self, robots: list[RobotCfg], field: Field, now: float, loops: int = 0):
        """loops: loops of the move table per robot before it ends by itself; 0 = until finish(). Every robot starts
        with the walk to its kickoff spot (step "home")."""
        self.cfg = {r.id: r for r in robots}
        self.f, self.loops, self.t0 = field, int(loops), now
        self.finishing = False
        # per robot: step = home | trot | circle | shuffle | spin | done (home -> the WARM_MOVES in order -> home ...;
        # done after the last home); t = when the step began; loop = loops started; recentres = moves ended early
        # by containment; near_t (added by _go) = since when it has been on its spot in the home step, None = not there
        self.st = {rid: {"step": "home", "t": now, "loop": 0, "recentres": 0} for rid in self.cfg}
        self.want: dict[str, tuple] = {rid: ("stop", "warmup") for rid in self.cfg}

    def finish(self) -> None:
        """End gracefully: every robot walks to its kickoff spot now."""
        self.finishing = True

    @staticmethod
    def move_s(step: str) -> float:
        """How long a move lasts, s: trot and shuffle from the table; the circle and the spin = one full turn."""
        w = WARM
        return {"trot": w["trot_s"], "circle": 2 * math.pi * w["circle_r"] / w["circle_v"], "shuffle": w["shuffle_s"],
                "spin": 2 * math.pi / w["spin_wz"]}[step]

    @staticmethod
    def move_cmd(step: str, t: float) -> Cmd:
        """The body-frame command of move `step`, t seconds into it (trot and shuffle change direction every half
        period). Tag "warmup"."""
        w = WARM
        if step == "trot":
            return Cmd(w["trot_v"] if int(t / w["trot_half_s"]) % 2 == 0 else -w["trot_v"], 0.0, 0.0, "warmup")
        if step == "circle":
            return Cmd(w["circle_v"], 0.0, w["circle_v"] / w["circle_r"], "warmup")
        if step == "shuffle":
            return Cmd(0.0, w["shuffle_vy"] if int(t / w["shuffle_half_s"]) % 2 == 0 else -w["shuffle_vy"], 0.0, "warmup")
        return Cmd(0.0, 0.0, w["spin_wz"], "warmup")

    def _ok(self, rid: str, pose, cmd: Cmd, spot, others, margin: float) -> bool:
        """Containment: where the command takes the robot in look_s stays in bounds."""
        k, c, s = WARM["look_s"], math.cos(pose.yaw), math.sin(pose.yaw)
        x, y = pose.x + k * (c * cmd.vx - s * cmd.vy), pose.y + k * (s * cmd.vx + c * cmd.vy)
        if abs(x) > self.f.length / 2 - margin or abs(y) > self.f.width / 2 - margin:
            return False
        if math.hypot(x - spot[0], y - spot[1]) > WARM["leash_m"]:
            return False
        return all(math.hypot(x - ox, y - oy) >= WARM["gap_m"] for ox, oy in others)

    def _go(self, rid: str, step: str, now: float, out: list[str]) -> None:
        """Enter a step for rid: its timer starts at now, the on-the-spot hold starts over; adds "step:<rid>:<step>"
        to the events `out`."""
        st = self.st[rid]
        st["step"], st["t"], st["near_t"] = step, now, None
        out.append(f"step:{rid}:{step}")

    def _home_done(self, rid: str, now: float, out: list[str]) -> None:
        """rid's home step is over (at its spot, or timed out): done, or the next warm-up loop."""
        st = self.st[rid]
        if self.finishing or (self.loops and st["loop"] >= self.loops):
            self._go(rid, "done", now, out)
        else:
            st["loop"] += 1
            self._go(rid, WARM_MOVES[0], now, out)

    def update(self, now: float, world: World | None, debug: dict, params: dict) -> list[str]:
        """Advance every robot. Returns events "step:<rid>:<step>", "recentre:<rid>" and "done"."""
        out: list[str] = []
        frac, margin = params.get("kickoff_x_frac", FLOW_DEFAULTS["kickoff_x_frac"]), show_margin(params)
        poses = {}
        for rid, o in ((world.robots.items()) if world else []):
            if now - o.t <= 0.6:
                poses[rid] = o.pose
        for rid, cfg in self.cfg.items():
            st, pose = self.st[rid], poses.get(rid)
            spot = kickoff_spot(cfg.team, self.f, frac)
            if self.finishing and st["step"] in WARM_MOVES:
                self._go(rid, "home", now, out)
            if pose is None:
                self.want[rid] = ("stop", "stale")
                if st["step"] == "home" and now - st["t"] > WARM["home_max_s"]:   # unseen: home still times out
                    self._home_done(rid, now, out)
                continue
            step, t = st["step"], now - st["t"]
            if step == "home":
                near = ((math.hypot(pose.x - spot[0], pose.y - spot[1]) < WARM["home_tol_m"]
                         and abs(_wrap(pose.yaw - spot[2])) < math.radians(WARM["home_yaw_deg"]))
                        or bool((debug.get(rid) or {}).get("done")))
                st["near_t"] = (now if st.get("near_t") is None else st["near_t"]) if near else None
                if (near and now - st["near_t"] >= WARM["home_hold_s"]) or t > WARM["home_max_s"]:
                    self._home_done(rid, now, out)
                else:
                    self.want[rid] = ("goto", (spot[0], spot[1], spot[2], WALK_VX))
                    continue
            step, t = st["step"], now - st["t"]     # read again: the home step may just have ended
            if step == "done":
                self.want[rid] = ("stop", "warmup")
                continue
            if t >= self.move_s(step):
                i = WARM_MOVES.index(step)
                self._go(rid, WARM_MOVES[i + 1] if i + 1 < len(WARM_MOVES) else "home", now, out)
                step, t = st["step"], 0.0
                if step == "home":
                    self.want[rid] = ("goto", (spot[0], spot[1], spot[2], WALK_VX))
                    continue
            cmd = self.move_cmd(step, t)
            others = [(p.x, p.y) for r, p in poses.items() if r != rid]
            if not self._ok(rid, pose, cmd, spot, others, margin):
                st["recentres"] += 1
                out.append(f"recentre:{rid}")
                self._go(rid, "home", now, out)
                self.want[rid] = ("goto", (spot[0], spot[1], spot[2], WALK_VX))
                continue
            self.want[rid] = ("app", cmd)
        if all(st["step"] == "done" for st in self.st.values()):
            out.append("done")
        return out

    def json(self, now: float) -> dict:
        """/state "warmup": per robot its step, the step in words, loops started and early returns (recentres)."""
        return {"loops": self.loops, "finishing": self.finishing, "time_s": round(now - self.t0, 1),
                "robots": {rid: {"step": st["step"], "words": WARM_WORDS.get(st["step"], st["step"]), "loop": st["loop"],
                                 "recentres": st["recentres"]} for rid, st in self.st.items()}}

    def summary(self, now: float) -> dict:
        """Run summary: the time, and per robot its loops and recentres."""
        j = self.json(now)
        return {"time_s": j["time_s"], "loops": {r: v["loop"] for r, v in j["robots"].items()},
                "recentres": {r: v["recentres"] for r, v in j["robots"].items()}}


class Ticker:
    """Plain-words feed of real brain decisions: role flips (with the travel-time reason) and
    debounced phase changes."""

    def __init__(self, debounce_s: float = 0.4, gap_s: float = 1.2, maxlen: int = 24):
        """debounce_s: a brain phase must hold this long before it is said. gap_s: at least this long between two
        phase lines of one robot. maxlen: lines kept (the oldest drop out)."""
        self.items: deque = deque(maxlen=maxlen)
        self.debounce_s, self.gap_s = debounce_s, gap_s
        self.role: dict[str, str] = {}                    # per robot: the last role announced
        self.cand: dict[str, tuple[str, float]] = {}      # per robot: (phase key seen now, since when)
        self.said: dict[str, tuple[str, float]] = {}      # per robot: (last phase key announced, when)
        self.n = 0                                        # running line number

    def clear(self) -> None:
        """Forget what was last said per robot (the lines stay): the next role and phase are announced afresh."""
        self.role.clear()
        self.cand.clear()
        self.said.clear()

    def add(self, rid: str | None, team: str | None, text: str, kind: str = "info") -> dict:
        """Append one line and return it. rid / team None = about the match, not one robot. t = wall clock
        HH:MM:SS. Kinds in use: info | role | phase | goal."""
        self.n += 1
        item = {"n": self.n, "t": time.strftime("%H:%M:%S"), "robot": rid, "team": team, "text": text, "kind": kind}
        self.items.append(item)
        return item

    def update(self, now: float, debug: dict, cfg: dict[str, RobotCfg], playing) -> list[dict]:
        """Per tick: the brains' debug dicts -> new lines (appended, and returned). A role line at once when a
        robot's role is first seen as, or changes between, attack and defend. A phase line when a phase with a TICKER
        sentence has held for debounce_s, is not the last one said for that robot, and gap_s has passed since."""
        new = []
        for rid in playing:
            d = debug.get(rid) or {}
            team = cfg[rid].team if rid in cfg else None
            role = d.get("role")
            if role in ("attack", "defend") and role != self.role.get(rid):
                new.append(self.add(rid, team, self._role_text(rid, role, d), "role"))
                self.role[rid] = role
            key = phase_key(d.get("phase"))
            if key not in TICKER:
                continue
            c = self.cand.get(rid)
            if not c or c[0] != key:
                self.cand[rid] = (key, now)
                continue
            said = self.said.get(rid)
            if (now - c[1] >= self.debounce_s and (not said or said[0] != key)
                    and (not said or now - said[1] >= self.gap_s)):
                self.said[rid] = (key, now)
                new.append(self.add(rid, team, f"{name(rid)}: {TICKER[key]}", "phase"))
        return new

    @staticmethod
    def _role_text(rid: str, role: str, d: dict) -> str:
        """The sentence for a role change. With numbers my_cost / opp_cost in the debug dict (this robot's and the
        other's seconds to the ball) it names the gap; brain.py sets neither today, so live lines are the plain ones."""
        my, opp = d.get("my_cost"), d.get("opp_cost")
        n = name(rid)
        if isinstance(my, (int, float)) and isinstance(opp, (int, float)):
            gap = opp - my
            if role == "attack":
                return (f"{n} attacks: reaches the ball {gap:.1f} s sooner" if gap > 0.05
                        else f"{n} attacks: nearest to the ball by its own goal")
            return f"{n} drops back to guard: the other robot is {-gap:.1f} s closer" if gap < -0.05 \
                else f"{n} drops back to guard the goal"
        return f"{n} attacks" if role == "attack" else f"{n} guards the goal"


# bridge ack "hold" reason (its part before "=") -> words for the banner
HOLD_WORDS = {"imu_stale": "balance sensor data stopped", "imu_tilt": "balance sensor reports a tilt",
              "imu_frozen": "balance sensor values frozen",
              "imu_stall": "balance sensor paused (standing, resumes by itself)",
              "imu_stall_long": "balance sensor stopped",
              "mux_unseen": "motion channel not found", "mux_not_subscribed": "motion channel not listening",
              "no_cmd_vel_publisher": "motion channel dropped", "mux_stalled": "motion channel stalled",
              "kick": "kicking (free kick)"}


def banners(cfg: dict[str, RobotCfg], playing, moving: bool, cmds: dict, imu_bad, mux_lost,
            lstat: dict | None, has_link: bool) -> list[dict]:
    """Plain-words reasons a robot that should be playing is stopped or held."""
    out = []
    for rid in playing:
        n, team = name(rid), cfg[rid].team
        L = (lstat or {}).get(rid) or {}
        tag = (getattr(cmds.get(rid), "tag", "") or "").split(":")[0]
        hold = L.get("hold")
        # one banner per robot: the first cause in this order
        if rid in imu_bad:
            text, lvl = f"{n} stopped: its balance sensor (IMU) reports bad data", "bad"
        elif rid in mux_lost:
            text, lvl = f"{n} stopped: the robot's motion channel dropped out", "bad"
        elif has_link and L and not L.get("connected"):
            text, lvl = f"{n}: no link to the robot", "bad"
        elif hold:
            text, lvl = f"{n} held by the robot: {HOLD_WORDS.get(str(hold).split('=')[0], hold)}", "warn"
        elif moving and tag in ("stale", "pose_stale"):
            text, lvl = f"{n} paused: lost sight of its tag", "warn"
        elif moving and tag == "brain_error":
            text, lvl = f"{n} stopped: software error (see Ops)", "bad"
        else:
            continue
        out.append({"robot": rid, "team": team, "level": lvl, "text": text})
    if moving and any((getattr(cmds.get(r), "tag", "") or "") == "ball_lost" for r in playing):
        out.append({"robot": None, "team": None, "level": "warn", "text": "Ball out of sight: robots holding still"})
    return out


def down_failed(op: dict | None) -> bool:
    """fcctl down finished without success (e.g. "still standing": lie-down not confirmed)."""
    return bool(op and op.get("op") == "down" and not op.get("running") and op.get("rc") not in (0, None))


DOWN_FAIL_TEXT = "STILL STANDING? down refused: hold the robot, then E-STOP (Esc)"


def rearm_word(reason: str | None) -> str:
    """What re-arms this latch: Get up (no homing), except an IMU fault (imu_*), which stays down until Ready."""
    return "Ready (IMU fault: check the IMU first)" if str(reason or "").startswith("imu_") else "Get up"


def estop_view(rid: str, e: dict, now: float, has_link: bool, sim: bool, resend_s: float) -> dict:
    """E-stop latch -> {level, text, confirmed, by, wall} for the UI. Never clears itself."""
    n, why = name(rid), e.get("reason") or ""
    if e.get("by") == "robot":
        text, lvl = f"{n} E-STOPPED by the robot ({why}): legs off. Re-arm = {rearm_word(why)}", "bad"
    elif e.get("confirmed") and e.get("legs_off") is False:   # the bridge latched; its controller manager not yet
        text, lvl = (f"{n} E-STOPPED (latched): legs off NOT confirmed yet, the robot retries. Hold it if it still "
                     "stands"), "bad"
    elif e.get("confirmed"):
        text, lvl = (f"{n} E-STOPPED: legs off, latched (sim). Re-arm = Get up" if sim else
                     f"{n} E-STOPPED: legs off, latched. Get up on its card (or on the stand: Stack off, then Home)"), "bad"
    elif (e.get("ssh") or {}).get("ok") is False:
        text, lvl = (f"{n} E-STOP over ssh NOT CONFIRMED ({e['ssh'].get('msg')}): press E-STOP again; else lift and "
                     "tilt it, or its power switch"), "bad"
    elif e.get("ssh_sending"):
        text, lvl = f"{n} E-STOP sent over ssh (no bridge): waiting for the robot", "bad"
    elif not has_link:
        text, lvl = (f"{n} E-STOP: link off, nothing was sent (it stops by itself in 0.25 s). Legs off: lift and tilt "
                     "it, or its power switch"), "bad"
    elif now - e["t"] < resend_s:
        text, lvl = f"{n} E-STOP sent: waiting for the robot to confirm", "bad"
    else:
        text, lvl = (f"{n} E-STOP NOT CONFIRMED by the robot: press E-STOP again; else lift and tilt it, or its power "
                     "switch"), "bad"
    return {"level": lvl, "text": text, "confirmed": bool(e.get("confirmed")), "by": e.get("by"), "wall": e.get("wall")}


def safety_banners(cfg: dict[str, RobotCfg], active, estops: dict, ops: dict, now: float, has_link: bool, sim: bool,
                   resend_s: float) -> list[dict]:
    """Banners that outrank play: latched e-stops and a refused down, for every active robot."""
    out = []
    views = {rid: estop_view(rid, estops[rid], now, has_link, sim, resend_s) for rid in active if rid in estops}
    # every robot latched and confirmed the same way: one banner instead of one per robot
    same = len(views) > 1 and len(views) == len(active) and all(v["confirmed"] and v["by"] != "robot" for v in views.values())
    if same:
        out.append({"robot": None, "team": None, "level": "bad", "kind": "estop",
                    "text": "ALL ROBOTS E-STOPPED: legs off, latched (sim). Re-arm = Get up" if sim else
                            "ALL ROBOTS E-STOPPED: legs off, latched. Get up on each card (or on the stand: Stack off, then Home)"})
    for rid in active:
        if rid in views and not same:
            out.append({"robot": rid, "team": cfg[rid].team, "level": "bad", "kind": "estop", "text": views[rid]["text"]})
        if down_failed(ops.get(rid)):
            out.append({"robot": rid, "team": cfg[rid].team, "level": "bad", "kind": "down",
                        "text": f"{name(rid)}: {DOWN_FAIL_TEXT}"})
    return out


READY_PHASES = ("homed", "standing", "ready")             # stack running: fcctl ready stands / links / re-arms, never homes
PHASE_FRESH_S = 15.0     # a robot.ready decision needs an fcctl phase at most this old (Pi reboot / battery swap)
LINK_GRACE_S = 5.0       # a Ready / Get up that ended "ready" must show bridge acks within this, else "no link"
GETUP_ASK = ("Robot on its belly or feet (not on its side)? Get up stands it up WITHOUT homing, clears the E-stop "
             "and rejoins play. Area clear, E-STOP (Esc) in reach?")
STAND_ASK = "Is the robot ON THE FLOOR (off the stand)? Ready stands it up and starts the link. Area clear, E-STOP (Esc) in reach?"
HOME_ASK = ("Is the robot ON THE STAND? The stack is off, so this HOMES the legs (they move to their zero pose). "
            "Then it stops, ready to stand.")
REARM_ASK = ("IMU fault latch: check the IMU (status, i2c-recover / imu-level) first. Re-arm stands it up again and "
             "clears the E-stop. Area clear, E-STOP (Esc) in reach?")
FELL_ASK = ("Did it fall or go limp? Marks it down: legs off (the E-STOP drop) and the match pauses. Then set it on "
            "its belly or feet and press Get up.")
STACK_OFF_ASK = ("Lies down (legs off if they are not already) and STOPS THE STACK. Getting back needs Home ON THE STAND, "
                 "then Ready.")
STOP_STACK_ASK = "Stops the robot stack: legs go limp. Support the robot first."
# READY card: one misclick mid-match took a robot out for a Ready (Dec 3 audit). The match: fcctl down stops the
# bridge at the end, so app._link_watch pauses it LINK_PAUSE_S after the link is gone, not at the press.
LIE_DOWN_ASK = ("Lie it down now? It lowers to its belly and its link stops. The stack stays homed: Ready stands it up "
                "again. A running match is not paused first: it plays on without it, then pauses (NO LINK) a few "
                "seconds later.")
BUSY_SAY = {"getup": "{n} GETTING UP", "down": "{n} LYING DOWN", "status": "CHECKING {n}",
            "battery": "READING {n}'S BATTERY", "stop": "{n}: STOPPING THE STACK"}
BUSY_LABEL = {"getup": "Getting up…", "down": "Lying down…", "status": "Checking…", "battery": "Battery…",
              "stop": "Stopping…"}


def phase_fresh(phase: str | None, age: float | None) -> bool:
    """The fcctl phase is known and at most PHASE_FRESH_S old (age in s; an unknown or negative age is not fresh)."""
    return phase is not None and age is not None and 0 <= age <= PHASE_FRESH_S


def ready_refusal(phase: str | None, age: float | None, home: bool) -> str | None:
    """Why robot.ready must not run now (None = go). fcctl ready HOMES the legs when the stack is off, so the
    decision needs a fresh phase: home=True only from a fresh "off" (operator confirmed: robot on the stand),
    home=False only from a fresh running-stack phase."""
    if not phase_fresh(phase, age):
        old = "unknown" if phase is None or age is None else f"{phase!r} is {age:.0f} s old"
        return f"phase {old}: run robot.status first (Ready may HOME the legs)"
    if home and phase != "off":
        return f"phase is {phase!r}, not off: nothing to home (status changed; press again)"
    if not home and phase == "off":
        return "stack is off: Ready would HOME the legs; robot on the stand, then robot.ready with home=true"
    if not home and phase not in READY_PHASES:
        return f"phase {phase!r}: check again (robot.status) or stop the stack"
    return None


def _act(op: str, label: str, args: dict | None = None, ask: str | None = None, k: str | None = None) -> dict:
    """One robot-card action for the UI (robot_state primary / more): op + args = the operation it runs, label = the
    button text, ask = the question to confirm first (None: none), k = its key (default: the op's last name part)."""
    return {"k": k or op.split(".")[-1], "op": op, "label": label, "args": args or {}, "ask": ask}


REARM = ("ready", "getup")     # the ops after which bridge acks are expected (robot_state: LINK_GRACE_S)
CHECK = _act("robot.status", "Check", k="check")
BATTERY = _act("robot.battery", "Battery")
STACK_OFF = _act("robot.down", "Stack off", ask=STACK_OFF_ASK, k="stack-off")
STOP_STACK = _act("robot.stop_stack", "Stop stack", ask=STOP_STACK_ASK)


def robot_state(source: str, host: str, dry_run: bool, phase: str | None, age: float | None, op: dict | None,
                latch: dict | None, linked: bool, detail: str = "", rid: str = "robot", now: float = 0.0) -> dict:
    """THE per-robot state for the card, the G key, Home all / Ready all and the Start check (one predicate:
    state READY). {state, say, primary, more, fail, label}: say = the one physical instruction (capitals), primary =
    the one action that applies ({k, op, label, args, ask} or None), more = the rest (the card's collapsed More).
      UNKNOWN  phase unknown (never checked, reset by a failure / stack stop) or ssh failed  -> Check
      OFF      stack off (also with a latch: only Home brings it back)                      -> Home ("on the stand?")
      HOMED    stack running, legs off or standing without a link                           -> Ready ("on the floor?")
      BUSY     an op runs (or a Ready that ended "ready" waits LINK_GRACE_S for acks)       -> nothing
      READY    phase ready + bridge acks + no latch                                         -> nothing (Start on Play)
      DOWN     latched, stack running or unknown: fell (robot cutoff, legs off, Mark fallen) -> Get up (Re-arm: IMU);
               the operator's E-STOP -> Get up too; on the stand, Stack off (then OFF: Home) under More
      ERROR    fault, or a fresh "ready" with no acks                                       -> Check again
    Home is never the primary outside OFF. Get up never homes (fcctl getup refuses a dead stack), so it is offered
    for a latch even when the phase is old or unknown. An old phase is shown as it was: the UI runs robot.status
    before any robot.ready and acts only if the fresh state is the one it asked about."""
    n = rid.upper()
    fail = op_failure(op)
    out = {"state": "UNKNOWN", "say": "", "primary": None, "more": [], "fail": fail, "label": ""}
    if source == "sim":
        return {**out, "state": "SIM"}
    if not host and not dry_run:
        return {**out, "state": "ERROR", "say": f"{n}: NO HOST IN robots.json"}
    o = (op or {}).get("op")
    if op and op.get("running"):
        if o == "ready":
            homing = op.get("home") is True       # Ready sends --no-home: only Home homes
            say = f"HOMING: KEEP {n} ON THE STAND" if homing else f"{n} STANDING UP"
            label = "Homing…" if homing else "Standing up…"
        else:
            say, label = BUSY_SAY.get(o, "{n}: " + str(o).upper()).format(n=n), BUSY_LABEL.get(o, f"{o}…")
        return {**out, "state": "BUSY", "say": say, "label": label}
    if o == "status" and op.get("rc") not in (0, None):
        return {**out, "state": "UNKNOWN", "say": f"{n} NOT REACHABLE: POWER, WI-FI", "primary": {**CHECK, "label": "Check again"}}
    fresh = phase_fresh(phase, age)
    if phase == "unknown" and latch is None:   # fcctl status: stack up, controller list unanswered (one missed discovery)
        return {**out, "state": "UNKNOWN", "say": f"{n}: CONTROLLERS DID NOT ANSWER: CHECK AGAIN",
                "primary": {**CHECK, "label": "Check again"}, "fail": fail or detail or None}
    if phase == "fault" or (fresh and phase not in (*READY_PHASES, "off", "starting", "unknown")):
        return {**out, "state": "ERROR", "say": f"{n} FAULT: SUPPORT IT, THEN STOP STACK" if phase == "fault" else
                f"{n}: PHASE {str(phase).upper()}", "primary": {**CHECK, "label": "Check again"},
                "more": [STOP_STACK], "fail": fail or detail or None}
    if phase == "off":
        return {**out, "state": "OFF", "say": f"PUT {n} ON THE STAND, THEN HOME",
                "primary": _act("robot.ready", "Home", {"home": True}, HOME_ASK, k="home"), "more": [BATTERY]}
    if phase == "starting":
        return {**out, "say": f"HOMING: KEEP {n} ON THE STAND", "primary": CHECK}
    if latch is not None:
        why = str(latch.get("reason") or "")
        if why.startswith("imu_"):
            return {**out, "state": "DOWN", "say": f"{n} IMU FAULT ({why}): CHECK THE IMU, THEN RE-ARM",
                    "primary": _act("robot.ready", "Re-arm", ask=REARM_ASK, k="rearm"), "more": [STACK_OFF]}
        getup = _act("robot.getup", "Get up", ask=GETUP_ASK, k="getup")
        if latch.get("by") == "robot" or why.startswith("fell"):    # a fall (the robot's cutoff, Mark fallen)
            return {**out, "state": "DOWN", "say": f"{n} FELL: SET IT ON ITS BELLY OR FEET, THEN GET UP",
                    "primary": getup, "more": [STACK_OFF]}
        # the operator's E-STOP (owner Dec 3: Get up, ~45 s, leads; the stand path costs a ~2 min re-home, too long
        # for the show window). On the stand, Stack off then Home (state OFF) still re-homes and re-arms it (More)
        return {**out, "state": "DOWN", "say": f"{n} STOPPED: BELLY OR FEET, THEN GET UP (OR ON THE STAND: STACK OFF)",
                "primary": getup, "more": [{**STACK_OFF, "ask": STACK_OFF_ASK + " Is it on the stand?"}]}
    if phase is None:
        return {**out, "say": f"{n}: NOT CHECKED YET", "primary": CHECK}
    if phase in ("homed", "standing"):
        return {**out, "state": "HOMED", "say": f"MOVE {n} TO THE FLOOR, THEN READY",
                "primary": _act("robot.ready", "Ready", ask=STAND_ASK, k="ready"), "more": [STACK_OFF, BATTERY]}
    if phase != "ready":   # an old phase that is none of the above (lowering, down, error...): acks alone never make READY
        return {**out, "say": f"{n}: PHASE {str(phase).upper()} IS OLD: CHECK", "primary": CHECK}
    if linked:   # phase ready: bridge acks are live evidence, however old the phase is
        return {**out, "state": "READY", "say": f"{n} IS READY",
                "more": [_act("estop", "Mark fallen", {"fell": True}, FELL_ASK, k="fell"),
                         _act("robot.down", "Lie down", {"keep_stack": True}, LIE_DOWN_ASK, k="down-keep"),
                         {**STACK_OFF, "label": "Lie down + stack off"}, BATTERY]}
    if o in REARM and now - (op or {}).get("t_end", -1e9) < LINK_GRACE_S and op.get("rc") == 0:
        return {**out, "state": "BUSY", "say": f"{n}: WAITING FOR ITS LINK", "label": "Linking…"}
    if fresh:    # the Pi says bridge up, the laptop gets no acks: checking again will not fix it
        return {**out, "state": "ERROR", "say": f"{n}: READY RAN, NO LINK: WI-FI", "primary": {**CHECK, "label": "Check again"},
                "more": [STOP_STACK], "fail": fail or "Pi bridge up, no acks here: Wi-Fi, udp_host or --no-link"}
    return {**out, "say": f"{n}: LINK DOWN", "primary": CHECK}


# Link round trip (rtt_p95_ms over the last ~7 s of acks) for the ready check. Measured: LAN ~8 ms, venue Wi-Fi
# CS.Test.PSK p95 75-85 ms played fine (Nov 27), campus Wi-Fi 200-250 ms was visibly late, Tailscale relay up to 1.1 s.
# At 0.3 m/s a 250 ms round trip is ~4 cm of stale command plus the camera's own lag: past that the robot overshoots
# the ball. The old 20 ms limit failed every real network, so it said nothing.
RTT_WARN_MS = 120.0
RTT_FAIL_MS = 250.0


def link_quality(p95: float | None) -> tuple[str, str]:
    """(level ok|warn|bad, short text) for a link round-trip p95 in ms; level off when unknown."""
    if p95 is None:
        return "off", "RTT unknown"
    text = f"RTT p95 {p95:.0f} ms"
    if p95 > RTT_FAIL_MS:
        return "bad", f"{text} (slow: over {RTT_FAIL_MS:.0f})"
    if p95 > RTT_WARN_MS:
        return "warn", f"{text} (over {RTT_WARN_MS:.0f})"
    return "ok", text


def calibration_note(cal: dict | None) -> str | None:
    """Short text for a camera calibration nobody has confirmed (eye.cal_status()): None when ok / no camera."""
    st = (cal or {}).get("state")
    if st == "suspect":
        return "cal unverified (suspect)"
    if st == "unverified":
        return "cal unverified"
    return None


FAIL_WORDS = {"bridge": "link didn't start", "verify": "link check failed", "stand": "didn't stand up",
              "waiting_operator": "software stand not accepted", "upright": "not upright", "imu": "IMU check failed",
              "imu_fault": "IMU fault", "starting": "homing failed", "not_homed": "not homed", "stack": "not homed",
              "rearm": "couldn't re-arm", "profile": "refused", "args": "refused", "estop": "stopped by E-STOP"}
FAIL_STRIP = ("bridge start failed: ", "start failed: ")   # fcctl's own prefix, already said by the word


def op_failure(op: dict | None) -> str | None:
    """Why the robot's last Home / Ready / Get up / Lie down did not finish, in one line for the card (None: it did, or
    it is still running). From fcctl's last JSON line: "at" names the step that failed (bridge -> "link didn't start:
    <bridge error>"), "msg"/"error" the reason; no JSON at all with rc 255 is ssh."""
    if not op or op.get("running") or op.get("op") not in ("ready", "getup", "down"):
        return None
    prog = op.get("progress") or {}
    if op.get("rc") in (0, None) and prog.get("ok") is not False and not prog.get("error"):
        return None
    word = {"getup": "Get up", "down": "Lie down"}.get(op["op"]) or ("Home" if op.get("home") else "Ready")
    msg = str(prog.get("error") or prog.get("msg") or "").strip()
    for p in FAIL_STRIP:
        if msg.startswith(p):
            msg = msg[len(p):]
    at = prog.get("at")
    if not msg and op.get("rc") == 255:
        return f"{word}: not reachable over ssh (power, Wi-Fi)"
    if at in FAIL_WORDS:
        return f"{word}: {FAIL_WORDS[at]}" + (f": {msg}" if msg else "")
    return f"{word} failed: {msg or 'exit ' + str(op.get('rc'))}"


def health(source: str, active: bool, seen: bool, L: dict | None, has_link: bool, op: dict | None,
           phase: str | None, imu_bad: bool, mux_lost: bool, estopped: bool = False) -> dict:
    """One traffic light per robot: level ok|warn|bad|off and a short text. Never claims ready
    without evidence: "Ready" needs fcctl phase ready; otherwise the best observed state."""
    if not active:
        return {"level": "off", "text": "not in this session"}
    if estopped:     # the card says why and what to do (robot_state); the light only says it is down
        return {"level": "bad", "text": "down: Get up on its card" if phase != "off" else "down, stack off: Home on the stand"}
    if down_failed(op):
        return {"level": "bad", "text": "still standing? hold it, then E-STOP"}
    if imu_bad:
        return {"level": "bad", "text": "IMU bad"}
    if mux_lost:
        return {"level": "bad", "text": "motion link lost"}
    if phase == "fault":
        return {"level": "bad", "text": "robot fault"}
    if source == "sim":
        return {"level": "ok" if seen else "warn", "text": "simulated" if seen else "not on the field"}
    if not has_link:
        return {"level": "off", "text": "link off (--no-link)"}
    if not L or not L.get("connected"):
        return {"level": "off", "text": "not connected"}
    if L.get("hold"):
        return {"level": "warn", "text": f"held: {L['hold']}"[:40]}
    rtt_lvl, rtt_text = link_quality(L.get("rtt_p95_ms"))
    if rtt_lvl == "bad":      # too late to play well: not ready (the Play ready check shows it)
        return {"level": "warn", "text": f"slow link: {rtt_text}"[:60]}
    if not seen:
        return {"level": "warn", "text": "not seen by camera"}
    if ((L.get("imu") or {}).get("level")) == "warn":
        return {"level": "warn", "text": "IMU warning"}
    if phase and phase != "ready":
        return {"level": "warn", "text": phase}
    text = "ready" if phase == "ready" else "link ok"
    return {"level": "ok", "text": f"{text} · {rtt_text}" if rtt_lvl == "warn" else text}

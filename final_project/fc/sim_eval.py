"""Batch validation of brain + sim. Run from final_project/:
    python -m fc.sim_eval [--seeds N] [--matches M] [--quick] [--off] [--preset NAME ...] [--set key=value ...]
                          [--field key=value ...] [--scen core human return moving] [--lag 0.3 0.7] [--floor]

Prints one table per error setting (errors ON = measured model, OFF = ideal), one column per
preset: `base` is params.json, any other name is params.json + fc/config/presets/NAME.json
(e.g. `--preset slow play` compares them side by side). `--set` overrides on top of every
column (to try a value before committing it). `--field` overrides field.json geometry the same way
(e.g. `--field goal_width=0.8` to try a wider marked goal). `--lag L ...` repeats every column at
a total lag L (camera latency L/2 + walker lag L/2; the brain's act_lag_s set to L/2, as if measured).
`--scen` picks row groups (default: core human return moving; vshuman and wall only when named): core (rows
below), human, return, moving; solo = the solo push
rows only (fast); goalie = the goalie and 1v1 rows of core. `--floor25` = FLOOR updated with the Nov 25 measurements (FLOOR25 below, cap 0.8, or the preset's `_stack.speed_cap`). `--floor` adds the
Nov 24 floor errors on top of the sim's (FLOOR below: 0.1 s camera latency, tag dropouts of 0.3-1.5 s,
fast gait at ~0.83 of the command and walking 8 deg right of its heading, slower walker onset, a ball
rolling at 0.18 m/s^2 deceleration: hand rolls of the old ball fit 0.12-0.29, median 0.15).

Rows:
- solo push: goals within 40 s from a random start, median time to goal (s).
- solo jitter (push runs, per robot-minute of play): wz reversals / reversals < 1 s apart, RMS of the
  commanded wz (rad/s).
- solo pace (push runs): mean true speed (m/s), median time to the first touch of the ball (s).
- alignment (push runs): |robot heading - direction ball -> attack goal centre| at the first touch of each
  possession (arrival). near ball: share of ticks within 0.6 m commanding |vy| > 0.03; shot = ball speed
  as it crosses the goal line (median).
- goalie: saves of the same shots that score on an empty net.
- 1v1 (the Coach assigns both robots' tasks, kickoff): goals per 3 min each side; deadlocks = the ball stayed within 10 cm
  for 10 s; traps = the sim referee nudged a wall ball.
- smoothness per robot-minute: wz reversals (|wz| > 0.25 one way, then the other); fast wz rev =
  reversals less than 1 s apart; side flips = changes of the way round the ball while orbiting.
- contact: true robot body speed at each first touch of the ball (solo push + 1v1); hard =
  touches above 0.45 m/s. bumps = robot-robot first touches (closing speed).
- pace: mean true robot speed in 1v1; gait switches /robot-min; "in band" = share of ticks with a
  forward command inside (0.45, 0.6), where the walker hovers at its gait switch.
- human (one robot in auto vs a scripted human, `--matches` x `--minutes`): every 4-9 s the human
  picks the ball up and either shoots at the robot's goal from its own half (60%) or rolls it to a
  spot outside the robot's third (40%). Robot goals / conceded per 3 min; saves of shots; role
  switches per min; reaction = shot -> brain role defend, shot -> true robot velocity toward its goal
  >= 0.1 m/s (median s, only when not already defending / on the line); right role = defend within
  1.5 s of a shot / no defend within 2 s of a roll.
- return: robot upfield, ball resting near it, a human shot at our goal at a random 1-4 s (from the
  human's spot if the robot is on the ball). auto: saves. forced (attack until the shot, then defend:
  the return run alone): reached the guard line (+-0.1 m, inside the mouth) within 8 s, median time
  from the shot, and the ball's median time to our goal line for comparison.
- vshuman (one robot in auto vs the modelled human HUMAN, each profile in HUMANS, `--matches` x `--minutes`; the app's stale stop at
  stale_stop_s is emulated): goals for / against per 3 min, human shots and touches (touches the brain flagged as
  foreign), role switches, wz reversals, metres walked, goal open = s per 3 min with the ball in our half and the
  robot neither on its guard line nor within 0.4 m of the ball; defend off line = role defend but not on the line;
  stalled while hidden = share of hidden ticks (robot or ball) with the robot standing off its line; recovery =
  s from the end of a hiding burst until the robot moves (> 0.1 m/s) or is on its line.
- wall: ball resting against a fence or in a corner (sim scenario wall_balls), robot in the open, 40 s: goals and
  median s for fence and corner balls; robot fence contacts / would-tip events (sim_body_half_w / _l, sim_tip_v) / referee traps.
- moving: ball rolled across the field (0.5-1.1 m/s), robot role attack from its own half: first
  touch within 6 s, that touch sends the ball toward the attack goal, goal within 15 s (median s).

Where it sits: an offline tool; the app's `sim_eval` test runs it as a child process (`python -m fc.sim_eval
<args>`) and shows the table. Each scenario function (solo, wall_solo, goalie, match, human_solo, vs_human,
return_test, moving_attack) builds its own Sim and Brain(s) for one seed and steps them at DT (30 Hz), most through
_loop; evaluate() runs them over the seeds and formats the rows; main() prints one table per error setting.
Seeds: solo s, goalie 1000 + s, match 2000 + s, return 3000 + s, moving 4000 + s, human 5000 + s, vshuman 6000 + s,
wall 7000 + s. Reads fc/config (field.json, robots.json, params.json, presets/NAME.json); writes only to stdout.
Units: metres, seconds, radians (degrees where a row says deg); field frame as in sim.py.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import random
import statistics
import time

from .brain import Brain, Coach, merged
from .core import CONFIG, Pose, load_field, load_params, load_robots
from .sim import Sim

DT = 1.0 / 30
PRESETS = CONFIG / "presets"
BAND = (0.45, 0.6)
FLOOR = {"sim_latency_s": 0.10, "sim_burst_per_s": 0.15, "sim_burst_s": 0.3, "sim_burst_s_max": 1.5,
         "sim_fast_v060": 0.50, "sim_fast_v075": 0.62, "sim_fast_v100": 0.75, "sim_fast_v150": 1.0,
         "sim_fast_dir_deg": -8.0, "sim_lag_s": 0.2, "sim_ball_decel": 0.18}
# Nov 25 floor: new evenly rolling ball (rollcal 0.149 m/s^2), fast gait 0.83-0.93 of the command (0.88 used),
# camera 31 fps at ~50 ms age (+ eye processing), walker speed cap 0.8 (sim_vx_clip)
FLOOR25 = {**FLOOR, "sim_ball_decel": 0.149, "sim_latency_s": 0.07, "sim_fast_v060": 0.53, "sim_fast_v075": 0.66,
           "sim_fast_v100": 0.88, "sim_fast_v150": 1.25, "sim_vx_clip": 0.8, "sim_ball_curve": 0.08}
# sim_ball_curve 0.08: a 0.3 m/s ball turns up to ~0.27 rad/s (~30 deg before it stops), a 1 m/s ball ~5 deg/s


class Jitter:
    """Command smoothness per robot: wz reversals (|wz| > 0.25 one way, then the other), reversals less
    than 1 s apart, sum of wz^2 for the RMS."""

    def __init__(self):
        self.sg, self.last, self.rev, self.fast, self.sq, self.n = {}, {}, 0, 0, 0.0, 0

    def add(self, k, c, t: float) -> None:
        """One tick: robot k's command c (None: no command this tick) at sim time t."""
        if c is None:
            return
        self.n += 1
        self.sq += c.wz * c.wz
        if abs(c.wz) > 0.25:
            sg = 1 if c.wz > 0 else -1
            if self.sg.get(k, sg) != sg:
                self.rev += 1
                self.fast += t - self.last.get(k, -9.0) < 1.0
                self.last[k] = t
            self.sg[k] = sg


def load_preset(name: str) -> dict:
    """A preset's parameter overrides (its keys starting with "_" left out); "base" = none."""
    if name == "base":
        return {}
    data = json.loads((PRESETS / f"{name}.json").read_text())
    return {k: v for k, v in data.items() if not k.startswith("_")}


def preset_cap(name: str) -> dict:
    """The preset's walker speed cap (`_stack.speed_cap`, set on the robot by `fcctl ready`) as the sim's vx clip."""
    if name == "base":
        return {}
    cap = json.loads((PRESETS / f"{name}.json").read_text()).get("_stack", {}).get("speed_cap")
    return {"sim_vx_clip": float(cap)} if cap else {}


def _loop(sim: Sim, brains: dict, params: dict, seconds: float, on_tick=None) -> None:
    """Run the brains against the sim for `seconds` at DT: observe -> Coach (with more than one brain) -> each
    brain's decide -> step. on_tick(cmds, dbgs) runs after every step; a true return ends the run. `params` is the
    live dict, read every tick (return_test changes role_mode in it mid-run)."""
    coach = Coach(brains, sim.f) if len(brains) > 1 else None  # 1v1: the Coach assigns both robots' tasks
    for _ in range(int(seconds / DT)):
        w = sim.observe()
        cmds, dbgs = {}, {}
        tasks = coach.update(w, params) if coach else {}
        for k, b in brains.items():
            if k in sim.bots:
                cmds[k], dbgs[k] = b.decide(w, {**params, **tasks[k]} if k in tasks else params)
        sim.step(cmds, DT)
        if on_tick and on_tick(cmds, dbgs):
            return


def _goals(sim):
    """The sim's goal events so far."""
    return [e for e in sim.events if e["type"] == "goal"]


def solo(field, robots, params, seed, limit=40.0, contacts=None):
    """One robot attacks a resting ball from a random start. Returns (goal time or None, own goal, stats)."""
    p = {**params, "role_mode": "auto"}
    sim = Sim(field, robots, p, seed)
    sim.reset("attack_solo")
    me = robots[0]
    brain = Brain(me, field)
    jit, near, st = Jitter(), Jitter(), {"speed": 0.0, "stop": 0}
    cc = field.ball_radius + field.robot_radius
    dr = {"poss": 0, "touch": 0, "in": False, "gap": 0.0, "ng": 0, "nc": 0, "check": [], "defl": [], "rec": [],
          "align": [], "talign": [], "prev": None, "vy": 0, "shot": None, "bsp": 0.0}

    def tick(c, d):
        jit.add(me.id, c.get(me.id), sim.t)
        if _goals(sim) and dr["shot"] is None:
            dr["shot"] = dr["bsp"]  # ball speed the tick before it crossed the line
        dr["bsp"] = math.hypot(sim.ball[2], sim.ball[3])
        bot = sim.bots.get(me.id)
        st["speed"] += math.hypot(bot.vx, bot.vy) if bot else 0.0
        st["stop"] += bool(bot) and math.hypot(bot.vx, bot.vy) < 0.05
        if bot:
            gap = math.hypot(sim.ball[0] - bot.x, sim.ball[1] - bot.y) - cc
            if gap < 0.6:
                near.add(me.id, c.get(me.id), sim.t)
                dr["vy"] += abs(getattr(c.get(me.id), "vy", 0.0)) > 0.03
            new = list(sim.contacts)[dr["nc"]:]
            dr["nc"] = len(sim.contacts)
            for ct in new:
                dr["touch"] += 1
                if not dr["in"]:
                    dr["in"], dr["poss"] = True, dr["poss"] + 1
                    g = math.atan2(-sim.ball[1], brain.att_x - sim.ball[0])  # heading error vs ball -> goal centre
                    dr["align"].append(abs(math.degrees(math.atan2(math.sin(g - bot.yaw), math.cos(g - bot.yaw)))))
                    px, py = dr["prev"][0] if dr["prev"] else (bot.x, bot.y)  # travel over the last 0.2 s (the hit follows it)
                    tv = math.atan2(bot.y - py, bot.x - px)
                    dr["talign"].append(abs(math.degrees(math.atan2(math.sin(g - tv), math.cos(g - tv)))))
                if dr["defl"] and dr["defl"][-1][1] is None:
                    dr["defl"][-1][1] = ct[0] - dr["defl"][-1][0]
                dr["check"].append(ct[0] + 0.15)
            dr["prev"] = (dr["prev"] or [])[-5:] + [(bot.x, bot.y)]
            if dr["in"] and gap > 0.6:
                dr["in"] = False
            if dr["in"]:
                dr["gap"] += max(0.0, gap)
                dr["ng"] += 1
            while dr["check"] and sim.t >= dr["check"][0]:
                t0c = dr["check"].pop(0) - 0.15
                bvx, bvy = sim.ball[2], sim.ball[3]
                if math.hypot(bvx, bvy) > 0.1 and abs(math.atan2(math.sin(math.atan2(bvy, bvx) - bot.yaw),
                                                                math.cos(math.atan2(bvy, bvx) - bot.yaw))) > math.radians(30):
                    dr["defl"].append([t0c, None])
        return bool(_goals(sim))

    t0 = sim.t
    _loop(sim, {me.id: brain}, p, limit, tick)
    if contacts is not None:
        contacts.extend(c[2] for c in sim.contacts)
    ev = _goals(sim)[0] if _goals(sim) else None
    n = max(1, jit.n)
    stats = {"min": (sim.t - t0) / 60, "rev": jit.rev, "fast": jit.fast, "sq": jit.sq, "n": jit.n,
             "speed": st["speed"] / n,
             "touch": (sim.contacts[0][0] - t0) if sim.contacts else None,
             "dr_touch": dr["touch"], "dr_poss": dr["poss"], "dr_gap": dr["gap"], "dr_ng": dr["ng"],
             "near_sq": near.sq, "near_n": near.n, "near_rev": near.rev,
             "defl": len(dr["defl"]), "rec": [x[1] for x in dr["defl"] if x[1] is not None and x[1] <= 8.0],
             "align": dr["align"], "talign": dr["talign"], "near_vy": dr["vy"], "shot": dr["shot"],
             "stop": st["stop"] / n, "switches": sum(b.switches for b in sim.bots.values()),
             "fence": sum(e["type"] == "wall" for e in sim.events), "tip": sum(e["type"] == "tip" for e in sim.events)}
    return (ev["t"] - t0 if ev and ev["team"] == me.team else None), bool(ev and ev["team"] != me.team), stats


def wall_solo(field, robots, params, seed, limit=40.0):
    """One robot attacks a ball resting against a fence or in a corner (scenario wall_balls)."""
    p = {**params, "role_mode": "auto"}
    sim = Sim(field, robots, p, seed)
    sim.reset("wall_balls")
    me = robots[0]
    bx, by = sim.ball[0], sim.ball[1]
    hl, hw = field.length / 2, field.width / 2
    corner = hl - abs(bx) < 0.25 and hw - abs(by) < 0.25
    t0 = sim.t
    _loop(sim, {me.id: Brain(me, field)}, p, limit, lambda c, d: bool(_goals(sim)))
    ev = _goals(sim)[0] if _goals(sim) else None
    n = lambda k: sum(e["type"] == k for e in sim.events)
    return {"corner": corner, "goal": ev["t"] - t0 if ev and ev["team"] == me.team else None,
            "own": bool(ev and ev["team"] != me.team), "wall": n("wall"), "tip": n("tip"), "trap": n("trapped")}


def goalie(field, robots, params, seed, empty=False, detail=False):
    """Shot on goal vs a keeper (role defend). detail: (saved, lateral error) where the error is |robot y - ball y|
    when the ball reaches the robot's x (or first touches it): how well the keeper was lined up at the shot."""
    p = {**params, "role_mode": "defend"}
    sim = Sim(field, robots, p, seed)
    sim.reset("shot_on_goal", **({"robots": [], "team": robots[0].team} if empty else {}))
    me = robots[0]
    brains = {me.id: Brain(me, field)}
    al = {"err": None}

    def tick(c, d):
        bot = sim.bots.get(me.id)
        if bot and al["err"] is None and (sim.contacts or (sim.ball[0] - bot.x) * sim.ball[2] >= 0):
            al["err"] = abs(bot.y - sim.ball[1])
        return bool(_goals(sim)) or math.hypot(sim.ball[2], sim.ball[3]) < 0.02

    _loop(sim, brains, p, 6.0, tick)
    return (not _goals(sim), al["err"]) if detail else not _goals(sim)


def match(field, robots, params, seed, minutes=3.0):
    """A 1v1 match from the kickoff for `minutes`, the Coach assigning both tasks. Returns the score and the raw
    numbers behind the 1v1 / smoothness / contact / pace rows (rates are per robot-minute where the row says so)."""
    p = {**params, "role_mode": "auto"}
    sim = Sim(field, robots, p, seed)
    sim.reset("kickoff")
    brains = {r.id: Brain(r, field) for r in robots}
    st = {"flips": 0, "roles": {}, "wz": {}, "flipwz": 0, "fastwz": 0, "lastrev": {}, "jerk": [], "last": {},
          "stall": 0, "anchor": (0.0, 0.0, 0.0), "side": {}, "sideflip": 0, "band": 0, "ticks": 0,
          "speed": [], "switch": 0, "bots": {}, "both": 0, "owned": 0, "gside": 0, "task": {}, "tasksw": 0}
    jit = Jitter()
    meter = Coach(brains, field)  # possession from sim truth (the coach's rule)
    pp = merged(p)

    def tick(cmds, dbgs):
        for k, b in brains.items():
            side = b.orbit_side
            if side and st["side"].get(k) and side != st["side"][k] and dbgs.get(k, {}).get("phase", "").endswith("route"):
                st["sideflip"] += 1
            if side:
                st["side"][k] = side
            r = b.role
            if st["roles"].get(k) not in (None, r):
                st["flips"] += 1
            st["roles"][k] = r
            c = cmds.get(k)
            jit.add(k, c, sim.t)
            prev = st["last"].get(k)
            if c:
                st["ticks"] += 1
                st["band"] += BAND[0] < c.vx < BAND[1]
            if c and prev:
                if abs(c.wz) > 0.25:  # a turn reversal: |wz| > 0.25 one way, then the other
                    sg = 1 if c.wz > 0 else -1
                    if st["wz"].get(k, sg) != sg:
                        st["flipwz"] += 1
                        if sim.t - st["lastrev"].get(k, -9.0) < 1.0:
                            st["fastwz"] += 1
                        st["lastrev"][k] = sim.t
                    st["wz"][k] = sg
                st["jerk"].append(abs(c.vx - prev.vx) / DT + abs(c.wz - prev.wz) / DT * 0.3)
            if c:
                st["last"][k] = c
        for k, bot in sim.bots.items():  # bots are rebuilt at each kickoff: sum switches per object
            st["speed"].append(math.hypot(bot.vx, bot.vy))
            st["bots"][id(bot)] = bot.switches
        bx, by = sim.ball[0], sim.ball[1]
        if sim.pause_until <= 0 and len(sim.bots) == 2:
            st["both"] += all(math.hypot(b.x - bx, b.y - by) < 0.5 for b in sim.bots.values())
            own = meter.possession(sim.t, {k: Pose(b.x, b.y, b.yaw) for k, b in sim.bots.items()}, (bx, by),
                                   (sim.ball[2], sim.ball[3]), pp)
            if own in sim.bots:  # the other robot nearer its own goal line than the ball
                j = next(k for k in sim.bots if k != own)
                s = 1.0 if brains[j].own_x > 0 else -1.0
                st["owned"] += 1
                st["gside"] += s * sim.bots[j].x > s * bx
        for k, d in dbgs.items():
            if d.get("task") and st["task"].get(k) not in (None, d["task"]):
                st["tasksw"] += 1
            st["task"][k] = d.get("task")
        ax, ay, at = st["anchor"]
        if math.hypot(bx - ax, by - ay) > 0.1 or sim.pause_until > 0:
            st["anchor"] = (bx, by, sim.t)
        elif sim.t - at > 10.0:
            st["stall"] += 1
            st["anchor"] = (bx, by, sim.t)
        return False

    _loop(sim, brains, p, minutes * 60, tick)
    n = len(robots)
    return {"goals": dict(sim.score), "flips_pm": st["flips"] / minutes / n,
            "wzflip_pm": st["flipwz"] / minutes / n, "fastwz_pm": st["fastwz"] / minutes / n,
            "side_pm": st["sideflip"] / minutes / n, "stalls": st["stall"],
            "jerk": statistics.mean(st["jerk"]) if st["jerk"] else 0.0,
            "traps": sum(e["type"] == "trapped" for e in sim.events),
            "contacts": [c[2] for c in sim.contacts], "bumps": [b[3] for b in sim.bumps],
            "speed": statistics.mean(st["speed"]) if st["speed"] else 0.0,
            "switch_pm": sum(st["bots"].values()) / minutes / n,
            "band": st["band"] / max(1, st["ticks"]), "wzrms": math.sqrt(jit.sq / max(1, jit.n)),
            "both": st["both"] / max(1, st["ticks"] / n), "poss_pm": meter.changes / minutes,
            "gside": st["gside"] / max(1, st["owned"]), "tasksw_pm": st["tasksw"] / minutes / n}


def _fastwz(c, k, st, t):
    """Count turn reversals less than 1 s apart (|wz| > 0.25 one way, then the other)."""
    if c and abs(c.wz) > 0.25:
        sg = 1 if c.wz > 0 else -1
        if st.setdefault("wz", {}).get(k, sg) != sg:
            if t - st.setdefault("lastrev", {}).get(k, -9.0) < 1.0:
                st["fastwz"] = st.get("fastwz", 0) + 1
            st["lastrev"][k] = t
        st["wz"][k] = sg


def _guard_line(field, team, params):
    """(s, x of the team's guard line): s = -1 when its own goal is at -x (blue), +1 for red."""
    s = -1.0 if team == "blue" else 1.0  # own goal side
    return s, s * (field.length / 2 - params.get("goalie_dist", 0.25))


def human_solo(field, robots, params, seed, minutes=3.0):
    """One robot (auto unless params say otherwise, e.g. role_mode=defend for a pure keeper) vs a
    scripted human who shoots at its goal or rolls the ball around."""
    p = {"role_mode": "auto", **params}
    me = robots[0]
    sim = Sim(field, robots, p, seed)
    sim.reset("kickoff", robots=[me.id])
    brain = Brain(me, field)
    r = random.Random(seed + 7)  # the human's own dice: brain changes do not reshuffle the script
    s, xl = _guard_line(field, me.team, p)
    hl, hw, gw = field.length / 2, field.width / 2, field.goal_width / 2
    third = params.get("solo_third", 0.333) * field.length
    st = {"next": 3.0, "ev": [], "flips": 0, "role": None, "d2a": 0}

    def close(e, t):
        e["end"] = t

    def tick(cmds, dbgs):
        t, bot = sim.t, sim.bots[me.id]
        role = brain.role
        if st["role"] not in (None, role):
            st["flips"] += 1
            st["d2a"] += role == "attack"
        st["role"] = role
        _fastwz(cmds.get(me.id), me.id, st, t)
        e = st["ev"][-1] if st["ev"] else None
        if e and "end" not in e:
            el = t - e["t"]
            if role == "defend" and e["defend"] is None:
                e["defend"] = el
            c, sn = math.cos(bot.yaw), math.sin(bot.yaw)
            vx_w = c * bot.vx - sn * bot.vy
            if e["move"] is None and (s * vx_w >= 0.1 or abs(bot.x - xl) < 0.15):
                e["move"] = el
            goals = [g for g in sim.events[e["n"]:] if g["type"] == "goal"]
            if goals:
                e["conceded"] = goals[0]["team"] != me.team
                close(e, t)
        if t >= st["next"] and sim.pause_until < 0:
            if e and "end" not in e:
                close(e, t)
            shot = r.random() < 0.6
            x, y = -s * r.uniform(0.2, 1.0), r.uniform(-0.7, 0.7)
            if shot:
                ty = r.uniform(-(gw - field.ball_radius), gw - field.ball_radius)
                sim.shoot(s * (hl + field.ball_radius + 0.03), ty, r.uniform(0.1, 0.5), x, y)
            else:  # roll to a spot outside the robot's third
                tx = s * (hl - third - r.uniform(0.2, 1.0))
                tx = max(-hl + 0.2, min(hl - 0.2, tx))
                sim.shoot(tx, r.uniform(-hw + 0.2, hw - 0.2), 0.05, x, y)
            # one record per human action: n = sim events before it (goals after it are found from there), role0 /
            # online0 = the robot's role and whether it stood on its guard line then, defend / move = s until it
            # took the defend role / moved back toward its goal (filled in by later ticks)
            st["ev"].append({"t": t, "n": len(sim.events), "shot": shot, "role0": role,
                             "online0": abs(bot.x - xl) < 0.15, "defend": None if role != "defend" else 0.0,
                             "move": None, "conceded": False})
            st["next"] = t + r.uniform(4.0, 9.0)
        return False

    _loop(sim, {me.id: brain}, p, minutes * 60, tick)
    goals = [g for g in sim.events if g["type"] == "goal"]
    return {"scored": sum(g["team"] == me.team for g in goals), "conceded": sum(g["team"] != me.team for g in goals),
            "ev": st["ev"], "flips_pm": st["flips"] / minutes, "d2a_pm": st["d2a"] / minutes, "fastwz_pm": st.get("fastwz", 0) / minutes}


# Modelled human opponent (ball-only, no body physics): walks to a spot behind the ball (re-aimed every react_s), and
# when within reach touches it every touch_s: inside shot range of our goal it shoots at the mouth (shot_p per touch),
# else it dribbles toward our goal (+-35 deg, dodging a robot in the way), sometimes traps it (12%) or boots it (12%).
# After a robot touch it hesitates after_robot_s. Its body hides the robot / ball from the camera in bursts while
# close. Profiles: "dribbler" (frequent small touches; the robot can win the ball) and "dominant" (not put off by robot
# touches: the robot hardly scores, like the Nov 25 floor game, 0-3).
HUMAN = {"speed": 0.4, "reach": 0.25, "react_s": 0.3, "touch_s": (0.25, 0.5), "after_robot_s": 1.2,
         "dribble_v": (0.2, 0.45), "boot_v": (0.9, 1.3), "shot_range": (0.6, 1.2), "shot_p": 0.08, "shot_vend": (0.2, 0.6),
         "hide_robot_r": 0.5, "hide_robot_per_s": 0.3, "hide_ball_r": 0.35, "hide_ball_per_s": 0.3, "hide_s": (0.5, 2.0)}
HUMANS = {"dribbler": {}, "dominant": {"after_robot_s": 0.3}}


def vs_human(field, robots, params, seed, minutes=3.0, human=None):
    """One robot in auto vs the modelled human (HUMAN). The app's stale stop is emulated: own tag older than
    stale_stop_s -> stop, the brain is not asked (as in app.py)."""
    from .core import Cmd
    hm = {**HUMAN, **(human or {})}
    p = {"role_mode": "auto", **params}
    me = robots[0]
    sim = Sim(field, robots, p, seed)
    sim.reset("kickoff", robots=[me.id])
    brain = Brain(me, field)
    r = random.Random(seed + 11)  # the human's own dice
    s, xl = _guard_line(field, me.team, p)  # s: side of our goal
    hl, gw, br = field.length / 2, field.goal_width / 2, field.ball_radius
    cc = br + field.robot_radius
    stale = p.get("stale_stop_s", 1.0)
    H = {"x": -s * 0.7, "y": 0.0, "tx": 0.0, "ty": 0.0, "react": 0.0, "next": 0.0, "robot_t": -9.0,
         "range": r.uniform(*hm["shot_range"])}
    st = {"flips": 0, "d2a": 0, "role": None, "dist": 0.0, "exposed": 0, "def_off": 0, "occ": 0, "occ_stall": 0,
          "stale": 0, "touch": 0, "shots": 0, "hid_r": 0, "hid_b": 0, "rec": [], "occ_end": None, "was_hid": False,
          "nc": 0, "sh": []}
    jit = Jitter()
    for _ in range(int(minutes * 60 / DT)):
        t = sim.t
        w = sim.observe()
        o = w.robots.get(me.id)
        if o is None or w.t - o.t > stale:
            c = Cmd.stop("stale")
            brain.sent(c)
            st["stale"] += 1
        else:
            c, _d = brain.decide(w, p)
        bot = sim.bots[me.id]
        bx, by, bvx, bvy = sim.ball
        paused = sim.pause_until > 0
        if len(sim.contacts) != st["nc"]:
            st["nc"] = len(sim.contacts)
            H["robot_t"] = t
        # --- the human
        if paused:
            H["x"], H["y"], H["next"] = -s * 0.7, 0.0, t + 0.5
        else:
            if t >= H["react"]:
                ux, uy = s * hl - bx, -by
                d = max(1e-6, math.hypot(ux, uy))
                H["tx"], H["ty"] = bx - 0.15 * ux / d + 0.3 * bvx, by - 0.15 * uy / d + 0.3 * bvy
                H["react"] = t + hm["react_s"]
            dx, dy = H["tx"] - H["x"], H["ty"] - H["y"]
            d = math.hypot(dx, dy)
            step = min(d, hm["speed"] * DT)
            if d > 1e-6:
                H["x"], H["y"] = H["x"] + dx / d * step, H["y"] + dy / d * step
            dhb = math.hypot(H["x"] - bx, H["y"] - by)
            if dhb < hm["reach"] and t >= H["next"] and t - H["robot_t"] >= hm["after_robot_s"]:
                if hl - s * bx < H["range"] and r.random() < hm["shot_p"]:  # in range: shoot at the mouth
                    vx, vy = sim.aim(bx, by, s * (hl + br + 0.03), r.uniform(-(gw - br), gw - br), r.uniform(*hm["shot_vend"]))
                    H["range"] = r.uniform(*hm["shot_range"])
                    st["shots"] += 1
                    st["sh"].append({"t": t, "n": len(sim.events), "nc": len(sim.contacts), "err": None, "end": False,
                                     "goal": False, "role": brain.role})
                else:
                    q = r.random()
                    ang = math.atan2(-by, s * hl - bx) + r.uniform(-0.6, 0.6)
                    rx, ry = bot.x - bx, bot.y - by
                    if math.hypot(rx, ry) < 0.7:  # robot in the way: go round it
                        rel = math.atan2(math.sin(math.atan2(ry, rx) - ang), math.cos(math.atan2(ry, rx) - ang))
                        if abs(rel) < 0.8:
                            ang -= math.copysign(1.1, rel)
                    v = r.uniform(*hm["dribble_v"]) if q < 0.76 else r.uniform(*hm["boot_v"])
                    vx, vy = (0.1 * bvx, 0.1 * bvy) if q > 0.88 else (v * math.cos(ang), v * math.sin(ang))
                if sim.kick(bx, by, vx, vy):
                    st["touch"] += 1
                H["next"] = t + r.uniform(*hm["touch_s"])
            # its body hides the robot / the ball
            if math.hypot(H["x"] - bot.x, H["y"] - bot.y) < hm["hide_robot_r"] and t > sim.hide.get(me.id, -9) + 0.3 \
                    and r.random() < hm["hide_robot_per_s"] * DT:
                sim.hide[me.id] = t + r.uniform(*hm["hide_s"])
                st["hid_r"] += 1
            if dhb < hm["hide_ball_r"] and t > sim.hide.get("ball", -9) + 0.3 and r.random() < hm["hide_ball_per_s"] * DT:
                sim.hide["ball"] = t + r.uniform(*hm["hide_s"])
                st["hid_b"] += 1
        sim.step({me.id: c}, DT)
        # --- metrics
        role = brain.role
        if st["role"] not in (None, role):
            st["flips"] += 1
            st["d2a"] += role == "attack"
        st["role"] = role
        jit.add(me.id, c, t)
        for e in st["sh"]:  # human shots: saved unless a goal against within 4 s; keeper's lateral error at the ball
            if e["end"]:
                continue
            if e["err"] is None and (len(sim.contacts) > e["nc"] or s * (sim.ball[0] - bot.x) >= 0):
                e["err"] = abs(bot.y - sim.ball[1])
            if any(g["type"] == "goal" and g["team"] != me.team for g in sim.events[e["n"]:]):
                e["goal"] = e["end"] = True
            elif t - e["t"] > 4.0:
                e["end"] = True
        spd = math.hypot(bot.vx, bot.vy)
        st["dist"] += spd * DT
        if paused:
            continue
        on_line = abs(bot.x - xl) < 0.2 and abs(bot.y) < gw + 0.05
        gap = math.hypot(bx - bot.x, by - bot.y) - cc
        st["exposed"] += hl - s * bx < hl and not on_line and gap > 0.4
        st["def_off"] += role == "defend" and not on_line
        hid = t < sim.hide.get(me.id, -9) or t < sim.hide.get("ball", -9)
        busy = spd > 0.1 or on_line
        if hid:
            st["occ"] += 1
            st["occ_stall"] += not busy
        elif st["was_hid"]:
            st["occ_end"] = t
        if st["occ_end"] is not None and not hid and (busy or t - st["occ_end"] > 5.0):
            st["rec"].append(t - st["occ_end"])
            st["occ_end"] = None
        st["was_hid"] = hid
    goals = [g for g in sim.events if g["type"] == "goal"]
    k = 3.0 / minutes
    return {"scored": sum(g["team"] == me.team for g in goals) * k, "conceded": sum(g["team"] != me.team for g in goals) * k,
            "flips_pm": st["flips"] / minutes, "d2a_pm": st["d2a"] / minutes, "rev_pm": jit.rev / minutes,
            "fastrev_pm": jit.fast / minutes, "dist": st["dist"] * k, "exposed": st["exposed"] * DT * k,
            "def_off": st["def_off"] * DT * k, "occ_stall": st["occ_stall"] / max(1, st["occ"]), "rec": st["rec"],
            "stale": st["stale"] * DT * k, "touch_pm": st["touch"] / minutes, "seen_pm": brain.touches / minutes,
            "hid_pm": (st["hid_r"] + st["hid_b"]) / minutes, "shots": st["shots"] * k,
            "sh": [(e["goal"], e["err"], e["role"]) for e in st["sh"]]}


def return_test(field, robots, params, seed, window=8.0, forced=False):
    """Robot upfield in auto; a human shot at its goal comes at a random 1-4 s. forced: attack until
    the shot, defend from the shot on (the return itself, without the role rule)."""
    p = {**params, "role_mode": "attack" if forced else "auto"}
    me = robots[0]
    sim = Sim(field, robots, p, seed)
    sim.reset("return")
    brain = Brain(me, field)
    s, xl = _guard_line(field, me.team, p)
    lim = field.goal_width / 2 + 0.1
    st = {"shot": None, "line": None, "arrive": None}

    def tick(cmds, dbgs):
        t, bot = sim.t, sim.bots[me.id]
        if st["shot"] is None:
            k = [e for e in sim.events if e["type"] == "kick"]
            if k:
                st["shot"] = k[0]["t"]
                if forced:
                    p["role_mode"] = "defend"
                bv = (k[0]["vx"], k[0]["vy"])
                st["arrive"] = brain._arrival((k[0]["x"], k[0]["y"]), bv, brain.own_x, {"ball_decel": sim.p["sim_ball_decel"]})[0]
            elif _goals(sim) or not sim.scheduled:
                return True
            return False
        el = t - st["shot"]
        if st["line"] is None and abs(bot.x - xl) < 0.1 and abs(bot.y) < lim:
            st["line"] = el
        return bool(_goals(sim)) and not forced or el > window or (forced and st["line"] is not None)
    _loop(sim, {me.id: brain}, p, 4.5 + window, tick)
    g = [e for e in _goals(sim) if st["shot"] is not None and e["t"] >= st["shot"]]
    if st["shot"] is None:
        return None  # the robot scored before the human shot
    return {"line": st["line"], "save": not (g and g[0]["team"] != me.team), "arrive": st["arrive"]}


def moving_attack(field, robots, params, seed):
    """Ball rolled across the field; the robot (role attack) must reach it and hit it toward goal."""
    p = {**params, "role_mode": "attack"}
    me = robots[0]
    sim = Sim(field, robots, p, seed)
    sim.reset("rolling_ball")
    brain = Brain(me, field)
    att = 1.0 if me.team == "blue" else -1.0
    st = {"touch": None, "dir": None, "goal": None}

    def tick(cmds, dbgs):
        if st["touch"] is None and sim.contacts:
            st["touch"] = sim.contacts[0][0]
        if st["touch"] is not None and st["dir"] is None and sim.t - st["touch"] >= 0.2:
            st["dir"] = att * sim.ball[2] > 0.05
        g = _goals(sim)
        if g:
            st["goal"] = g[0]["t"] if g[0]["team"] == me.team else None
            return True
        return False
    _loop(sim, {me.id: brain}, p, 15.0, tick)
    return {"hit": st["touch"] is not None and st["touch"] <= 6.0, "toward": bool(st["dir"]), "goal": st["goal"]}


def lag_over(total: float) -> dict:
    """Total loop lag split evenly between camera latency and walker lag; the brain told the walker part."""
    return {"sim_latency_s": total / 2, "sim_lag_s": total / 2, "act_lag_s": total / 2}


def _med(xs):
    """Median; NaN for an empty list."""
    return statistics.median(xs) if xs else float("nan")


def _pct(xs, q):
    """The q quantile (q in 0..1, nearest rank); 0 for an empty list."""
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * len(xs)))] if xs else 0.0


def evaluate(seeds: int, errors: bool, minutes: float, matches: int, overrides: dict | None = None,
             field_over: dict | None = None, scen=("core",)) -> dict:
    """Metrics for one parameter set: {row label: formatted value} plus raw numbers under '_raw'."""
    field, robots, params = load_field(), load_robots(), load_params()
    if field_over:
        field = dataclasses.replace(field, **field_over)
    params = {**params, **(overrides or {}), "sim_errors": int(errors)}
    out, raw = {}, {}
    if "core" in scen:
        _core(out, raw, field, robots, params, seeds, minutes, matches)
    elif "solo" in scen:
        _core(out, raw, field, robots, params, seeds, minutes, matches, solo_only=True)
    if "goalie" in scen and "core" not in scen:
        _team(out, raw, field, robots, params, seeds, minutes, matches, [])
    if "human" in scen:
        _human(out, raw, field, robots, params, matches, minutes)
    if "vshuman" in scen:
        _vshuman(out, raw, field, robots, params, matches, minutes)
    if "return" in scen:
        res = [x for x in (return_test(field, robots, params, 3000 + s) for s in range(seeds)) if x]
        n = max(1, len(res))
        raw["ret_save"] = sum(x["save"] for x in res) / n
        out["return (auto): saves"] = f"{sum(x['save'] for x in res)}/{len(res)} ({100 * raw['ret_save']:.0f}%)"
        fr = [x for x in (return_test(field, robots, params, 3000 + s, forced=True) for s in range(seeds)) if x]
        line = [x["line"] for x in fr if x["line"] is not None]
        raw.update(ret_line=len(line) / max(1, len(fr)), ret_med=_med(line),
                   ret_ball=_med([x["arrive"] for x in fr if x["arrive"] < math.inf]))
        out["return (forced): on line / median s, ball s"] = (f"{len(line)}/{len(fr)}, {raw['ret_med']:.1f}, "
                                                              f"{raw['ret_ball']:.1f}")
    if "wall" in scen:
        res = [wall_solo(field, robots, params, 7000 + s) for s in range(seeds)]
        for lab, rs in (("wall", [x for x in res if not x["corner"]]), ("corner", [x for x in res if x["corner"]])):
            g = [x["goal"] for x in rs if x["goal"] is not None]
            raw.update({f"wb_{lab}_goal": len(g) / max(1, len(rs)), f"wb_{lab}_med": _med(g)})
            out[f"wall_balls {lab}: goals <=40 s, median s"] = f"{len(g)}/{len(rs)}, {_med(g):.1f}"
        raw.update(wb_wall=sum(x["wall"] for x in res), wb_tip=sum(x["tip"] for x in res))
        out["wall_balls: fence contacts / tips / traps"] = (f"{raw['wb_wall']} / {raw['wb_tip']} / "
                                                         f"{sum(x['trap'] for x in res)}")
        out["wall_balls: runs with a tip, own goals"] = f"{sum(x['tip'] > 0 for x in res)}/{seeds}, {sum(x['own'] for x in res)}"
    if "moving" in scen:
        res = [moving_attack(field, robots, params, 4000 + s) for s in range(seeds)]
        g = [x["goal"] for x in res if x["goal"] is not None]
        raw.update(mov_hit=sum(x["hit"] for x in res) / seeds, mov_toward=sum(x["toward"] for x in res) / seeds,
                   mov_goal=len(g) / seeds, mov_med=_med(g))
        out["moving: hit <=6 s / toward goal / goal <=15 s"] = (f"{sum(x['hit'] for x in res)}/"
                                                             f"{sum(x['toward'] for x in res)}/{len(g)} of {seeds}")
        out["moving: median s to goal"] = f"{raw['mov_med']:.1f}"
    out["_raw"] = raw
    return out


def _human(out, raw, field, robots, params, matches, minutes):
    """The human rows: human_solo for `matches` seeds (5000 + s), added to out (text) and raw (numbers)."""
    ms = [human_solo(field, robots, params, 5000 + s, minutes) for s in range(matches)]
    k = 3 / minutes / matches
    ev = [e for m in ms for e in m["ev"]]
    shots = [e for e in ev if e["shot"]]
    rolls = [e for e in ev if not e["shot"]]
    saves = sum(not e["conceded"] for e in shots)
    rd = [e["defend"] for e in shots if e["role0"] != "defend" and e["defend"] is not None]
    rm = [e["move"] for e in shots if not e["online0"] and e["move"] is not None]
    right_s = sum(e["defend"] is not None and e["defend"] <= 1.5 for e in shots)
    right_r = sum(e["defend"] is None or e["defend"] > 2.0 for e in rolls)
    raw.update(h_scored=sum(m["scored"] for m in ms) * k, h_conceded=sum(m["conceded"] for m in ms) * k,
               h_saves=saves / max(1, len(shots)), h_flips=statistics.mean(m["flips_pm"] for m in ms),
               h_react_def=_med(rd), h_react_move=_med(rm), h_right_shot=right_s / max(1, len(shots)),
               h_right_roll=right_r / max(1, len(rolls)), h_fastwz=statistics.mean(m["fastwz_pm"] for m in ms),
               h_d2a=statistics.mean(m["d2a_pm"] for m in ms))
    out[f"human ({matches}x{minutes:g} min): robot goals / conceded /3min"] = (f"{raw['h_scored']:.1f} / "
                                                                         f"{raw['h_conceded']:.1f}")
    out["human: saves of shots"] = f"{saves}/{len(shots)} ({100 * raw['h_saves']:.0f}%)"
    out["human: role switches /min, defend->attack /min"] = f"{raw['h_flips']:.1f}, {raw['h_d2a']:.1f}"
    out["human: react s, ->defend / ->moving back"] = f"{raw['h_react_def']:.2f} / {raw['h_react_move']:.2f}"
    out["human: right role, shots / rolls"] = (f"{100 * raw['h_right_shot']:.0f}% / "
                                               f"{100 * raw['h_right_roll']:.0f}%")
    out["human: fast wz rev /min"] = f"{raw['h_fastwz']:.1f}"


def _vshuman(out, raw, field, robots, params, matches, minutes):
    """The vshuman rows: vs_human for `matches` seeds (6000 + s) per profile in HUMANS."""
    for hn, hv in HUMANS.items():
        ms = [vs_human(field, robots, params, 6000 + s, minutes, human=hv) for s in range(matches)]

        def m(k):
            return statistics.mean(x[k] for x in ms)
        rec = [v for x in ms for v in x["rec"]]
        raw.update({f"vh_{hn}_{k}": v for k, v in (("for", m("scored")), ("against", m("conceded")), ("flips", m("flips_pm")),
                                                   ("rev", m("rev_pm")), ("fastrev", m("fastrev_pm")), ("exposed", m("exposed")),
                                                   ("stall", m("occ_stall")), ("rec", _med(rec)))})
        h = f"vsH {hn[:5]}"
        out[f"{h} ({matches}x{minutes:g}): goals for/against /3min"] = f"{m('scored'):.1f} / {m('conceded'):.1f}"
        sh = [e for x in ms for e in x["sh"]]
        errs = [e[1] for e in sh if e[1] is not None and e[2] == "defend"]
        raw.update({f"vh_{hn}_saves": sum(not e[0] for e in sh) / max(1, len(sh)), f"vh_{hn}_gkerr": _med(errs)})
        out[f"{h}: shots saved; keeper lat err med/p90 m"] = (f"{sum(not e[0] for e in sh)}/{len(sh)}; "
                                                             f"{_med(errs):.2f}/{_pct(errs, 0.9):.2f} (n {len(errs)})")
        out[f"{h}: shots /3min, touches /min (seen)"] = f"{m('shots'):.1f}, {m('touch_pm'):.0f} ({m('seen_pm'):.0f})"
        out[f"{h}: role sw /min, def->att; walked m"] = f"{m('flips_pm'):.1f}, {m('d2a_pm'):.1f}; {m('dist'):.0f}"
        out[f"{h}: wz rev / fast rev /min"] = f"{m('rev_pm'):.1f} / {m('fastrev_pm'):.1f}"
        out[f"{h}: goal open s, defend off line s"] = f"{m('exposed'):.0f}, {m('def_off'):.0f}"
        out[f"{h}: hidden /min, stalled, stale-stop s"] = f"{m('hid_pm'):.0f}, {100 * m('occ_stall'):.0f}%, {m('stale'):.0f}"
        out[f"{h}: recovery after hidden med/p90 s"] = f"{_med(rec):.2f} / {_pct(rec, 0.9):.1f}"


def _core(out, raw, field, robots, params, seeds, minutes, matches, solo_only=False):
    """The solo push rows (solo for seeds 0 .. seeds - 1), then the goalie and 1v1 rows (_team) unless solo_only."""
    contacts = []
    res = [solo(field, robots, params, s, contacts=contacts) for s in range(seeds)]
    times = [t for t, _, _ in res if t is not None]
    med = statistics.median(times) if times else float("nan")
    raw["solo_push_rate"], raw["solo_push_med"] = len(times) / seeds, med
    out["solo push: goals (<=40 s)"] = f"{len(times)}/{seeds} ({100 * len(times) / seeds:.0f}%)"
    out["solo push: median s / own goals"] = f"{med:.1f} / {sum(o for _, o, _ in res)}"
    ss = [x for _, _, x in res]
    mins = sum(x["min"] for x in ss) or 1.0
    raw.update(solo_rev=sum(x["rev"] for x in ss) / mins, solo_fastrev=sum(x["fast"] for x in ss) / mins,
               solo_wzrms=math.sqrt(sum(x["sq"] for x in ss) / max(1, sum(x["n"] for x in ss))),
               solo_speed=statistics.mean(x["speed"] for x in ss),
               solo_touch=_med([x["touch"] for x in ss if x["touch"] is not None]),
               solo_p90=_pct(times, 0.9))
    out["solo push: p90 s"] = f"{raw['solo_p90']:.1f}"
    out["solo jitter: wz rev / fast rev /min, wz rms"] = (f"{raw['solo_rev']:.1f} / {raw['solo_fastrev']:.1f}, "
                                                         f"{raw['solo_wzrms']:.2f}")
    out["solo pace: mean speed m/s, s to ball"] = f"{raw['solo_speed']:.2f}, {raw['solo_touch']:.1f}"
    raw.update(solo_stop=statistics.mean(x["stop"] for x in ss), solo_switch=sum(x["switches"] for x in ss) / mins)
    out["motion: stopped % (<0.05 m/s), gait switches /min"] = (f"{100 * raw['solo_stop']:.0f}%, "
                                                               f"{raw['solo_switch']:.1f}")
    out["solo: fence contacts / tips"] = f"{sum(x['fence'] for x in ss)} / {sum(x['tip'] for x in ss)}"
    nn = sum(x["near_n"] for x in ss)
    rec = [r for x in ss for r in x["rec"]]
    nd = sum(x["defl"] for x in ss)
    raw.update(dr_tpp=sum(x["dr_touch"] for x in ss) / max(1, sum(x["dr_poss"] for x in ss)),
               dr_gap=sum(x["dr_gap"] for x in ss) / max(1, sum(x["dr_ng"] for x in ss)),
               near_rms=math.sqrt(sum(x["near_sq"] for x in ss) / max(1, nn)),
               near_rev=sum(x["near_rev"] for x in ss) / max(1e-6, nn * DT / 60),
               defl=nd, rec_med=_med(rec), rec_ok=len(rec) / max(1, nd))
    out["dribble: touches/possession, gap m"] = f"{raw['dr_tpp']:.1f}, {raw['dr_gap']:.2f}"
    out["near ball (<0.6 m): wz rms, rev/min"] = f"{raw['near_rms']:.2f}, {raw['near_rev']:.1f}"
    out["deflections: n, re-touch <=8 s, median s"] = (f"{nd}, {100 * raw['rec_ok']:.0f}%, "
                                                       f"{raw['rec_med']:.1f}")
    al = [a for x in ss for a in x["align"]]
    sh = [x["shot"] for x in ss if x["shot"] is not None]
    ta = [a for x in ss for a in x["talign"]]
    raw.update(align_med=_med(al), align_p90=_pct(al, 0.9), talign_med=_med(ta),
               near_vy=sum(x["near_vy"] for x in ss) / max(1, nn), shot_med=_med(sh))
    out["align at arrival deg: heading med/p90, travel med"] = (f"{raw['align_med']:.0f} / {raw['align_p90']:.0f}, "
                                                             f"{raw['talign_med']:.0f}")
    out["near ball: vy in use %, shot m/s at goal"] = f"{100 * raw['near_vy']:.0f}%, {raw['shot_med']:.2f}"
    if not solo_only:
        _team(out, raw, field, robots, params, seeds, minutes, matches, contacts)


def _team(out, raw, field, robots, params, seeds, minutes, matches, contacts):
    """Goalie saves and 1v1 rows."""
    empty = seeds - sum(goalie(field, robots, params, 1000 + s, empty=True) for s in range(seeds))
    res = [goalie(field, robots, params, 1000 + s, detail=True) for s in range(seeds)]
    saves = sum(r[0] for r in res)
    errs = [r[1] for r in res if r[1] is not None]
    raw["saves"], raw["gk_err"] = saves / seeds, _med(errs)
    out["goalie: saves, lateral err med/p90 m"] = (f"{saves}/{seeds} ({100 * saves / seeds:.0f}%), "
                                                  f"{_med(errs):.2f}/{_pct(errs, 0.9):.2f}")
    out["goalie: empty net scores"] = f"{empty}/{seeds}"
    ms = [match(field, robots, params, 2000 + s, minutes) for s in range(matches)]
    k = 3 / minutes / matches
    gb, gr = sum(m["goals"]["blue"] for m in ms) * k, sum(m["goals"]["red"] for m in ms) * k
    raw.update(goals=gb + gr, stalls=sum(m["stalls"] for m in ms),
               fastwz=statistics.mean(m["fastwz_pm"] for m in ms), side=statistics.mean(m["side_pm"] for m in ms))
    out[f"1v1 ({matches}x{minutes:g} min): goals/3 min blue-red (total)"] = f"{gb:.1f}-{gr:.1f} ({gb + gr:.1f})"
    out["1v1: deadlocks / traps"] = f"{raw['stalls']} / {sum(m['traps'] for m in ms)}"
    out["1v1: role flips /robot-min"] = f"{statistics.mean(m['flips_pm'] for m in ms):.1f}"
    out["smooth: wz rev / fast wz rev /min"] = (f"{statistics.mean(m['wzflip_pm'] for m in ms):.1f} / "
                                               f"{raw['fastwz']:.1f}")
    out["smooth: side flips /min, jerk"] = f"{raw['side']:.1f}, {statistics.mean(m['jerk'] for m in ms):.2f}"
    out["smooth: 1v1 wz rms"] = f"{statistics.mean(m['wzrms'] for m in ms):.2f}"
    contacts += [c for m in ms for c in m["contacts"]]
    bumps = [b for m in ms for b in m["bumps"]]
    raw["contact_mean"] = statistics.mean(contacts) if contacts else 0.0
    out["contact m/s: mean / p90 / hard>0.45"] = (f"{raw['contact_mean']:.2f} / {_pct(contacts, 0.9):.2f} / "
                                                 f"{100 * sum(c > 0.45 for c in contacts) / max(1, len(contacts)):.0f}%")
    out["bumps /3 min, closing m/s mean / max"] = (f"{len(bumps) * k:.1f}, "
                                                   f"{statistics.mean(bumps) if bumps else 0:.2f} / {max(bumps, default=0):.2f}")
    out["1v1: both <0.5 m of ball %, poss changes /min"] = (f"{100 * statistics.mean(m['both'] for m in ms):.0f}%, "
                                                         f"{statistics.mean(m['poss_pm'] for m in ms):.1f}")
    out["1v1: goal-side in opp poss %, task sw /min"] = (f"{100 * statistics.mean(m['gside'] for m in ms):.0f}%, "
                                                       f"{statistics.mean(m['tasksw_pm'] for m in ms):.1f}")
    out["pace: 1v1 mean speed m/s"] = f"{statistics.mean(m['speed'] for m in ms):.2f}"
    out["pace: gait switches /min, in band"] = (f"{statistics.mean(m['switch_pm'] for m in ms):.1f}, "
                                                f"{100 * statistics.mean(m['band'] for m in ms):.1f}%")


def run(seeds: int, errors: bool, minutes: float, matches: int, overrides: dict | None = None) -> list[str]:
    """One parameter set as text lines (kept for callers of the old interface)."""
    res = evaluate(seeds, errors, minutes, matches, overrides)
    return [f"{k:44s} {v}" for k, v in res.items() if not k.startswith("_")]


def table(cols: dict[str, dict]) -> list[str]:
    """Text table from {column name: evaluate() result}: one line per row label, one right-aligned column each."""
    names = list(cols)
    rows = [k for k in next(iter(cols.values())) if not k.startswith("_")]
    w = max(18, *(len(n) + 2 for n in names))
    lines = [f"{'':44s}" + "".join(f"{n:>{w}s}" for n in names)]
    for r in rows:
        lines.append(f"{r:44s}" + "".join(f"{cols[n].get(r, '-'):>{w}s}" for n in names))
    return lines


def main() -> None:
    """Command line: one parameter column per preset (times each --lag), one printed table per error setting."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=30)
    ap.add_argument("--matches", type=int, default=4)
    ap.add_argument("--minutes", type=float, default=3.0)
    ap.add_argument("--quick", action="store_true", help="10 seeds, 2 matches")
    ap.add_argument("--off", action="store_true", help="also run with errors OFF")
    ap.add_argument("--preset", nargs="*", default=["base"], metavar="NAME",
                    help="columns: 'base' (params.json) or fc/config/presets/NAME.json on top of it")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="override params.json (JSON values)")
    ap.add_argument("--field", nargs="*", default=[], metavar="KEY=VALUE", help="override field.json (numbers)")
    ap.add_argument("--scen", nargs="*", default=["core", "human", "return", "moving"],
                    help="row groups: core human return moving solo goalie vshuman wall")
    ap.add_argument("--floor", action="store_true", help="add the Nov 24 floor errors (FLOOR) to the sim's")
    ap.add_argument("--floor25", action="store_true", help="Nov 25 floor (FLOOR25: new ball, gait 0.88, cap 0.8)")
    ap.add_argument("--lag", nargs="*", type=float, default=[], metavar="S",
                    help="total lag(s) in s; one column per preset and lag")
    a = ap.parse_args()
    over, setover = {}, {}
    for kv in a.set:
        k, _, v = kv.partition("=")
        try:
            over[k] = setover[k] = json.loads(v)
        except json.JSONDecodeError:
            over[k] = setover[k] = v
    fover = {k: float(v) for k, _, v in (kv.partition("=") for kv in a.field)}
    if a.floor:
        over = {**FLOOR, **over}
    if a.floor25:
        over = {**FLOOR25, **over}
    if over:
        print("overrides:", over)
    if fover:
        print("field:", fover)
    if a.quick:
        a.seeds, a.matches = 10, 2
    t0 = time.time()
    names = a.preset or ["base"]
    presets = {n: load_preset(n) for n in names}
    caps = {n: preset_cap(n) for n in names}
    if a.lag:
        caps = {f"{n}@{L:g}": caps[n] for n in presets for L in a.lag}
        presets = {f"{n}@{L:g}": {**pv, **lag_over(L)} for n, pv in presets.items() for L in a.lag}
    for errors in ((True, False) if a.off else (True,)):
        print(f"== errors {'ON ' if errors else 'OFF'} ==")
        # the preset's walker cap beats FLOOR25's 0.8 when the floor model applies; --set beats both
        cols = {n: evaluate(a.seeds, errors, a.minutes, a.matches,
                            {**pv, **over, **(caps[n] if a.floor25 else {}), **setover}, field_over=fover,
                            scen=tuple(a.scen)) for n, pv in presets.items()}
        for line in table(cols):
            print(line)
    print(f"({time.time() - t0:.0f}s)")


if __name__ == "__main__":
    main()

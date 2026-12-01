# Pupper FC demo plan (Thu Dec 3, 2026)

Updated Nov 30 (first two-robot matches on the floor). Current state: [STATUS.md](STATUS.md). Floor procedure:
[RUNBOOK.md](RUNBOOK.md). Numbers marked sim are targets until measured on the floor. On stage the robot **shoots by
running through the ball**: no kick policy in this demo.

## The vision: a 1v1 exhibition match

Two Puppers play a short, watchable game. Nobody drives; the Play screen shows what each robot sees and why.

1. **Warm-up (W)** while Shrish talks: each robot trots, circles, shuffles and spins at its kickoff spot (inside the
   fence margin, away from the other). **W** again: both walk to their spots facing the field.
2. **Kickoff (K)**: robots on the 25 % / 75 % lines, referee puts the ball on the centre spot, big **3-2-1**, play.
3. **90 s match**, the Coach assigning tasks (one on the ball, the other shadows goal-side or keeps goal).
4. **Goal**: the scorer spins on the spot; both walk back to their kickoff spots; referee re-spots the ball; 3-2-1.
   **P** starts play if the flow waits on a misread ball or spot. **Space** stops everything at once.
5. Full time: end card (score, time played, referee touches).

**Target: ≥ 2 goals per 90 s game.** Floor: one robot vs Shrish 5–1 (Nov 27); two robots 1–0 over 90 s (Nov 30, one of three matches reached full time). Sim 1v1 with preset `play` (Nov 28 rehearsal, the
app's show flow, sim referee for traps): **1.0 goals per 90 s, 7 of 25 games reach 2**; `sim_eval --floor25` 3.3 goals
/ 3 min. `aggression` 1.0 gave 4.0 / 3 min with harder bumps (closing max 0.64 m/s): floor-check anti-ram first
([notes/brain.md](notes/brain.md#1v1-coach-2026-11-27-sim-only)). The biggest lever is fewer corner traps, not the Coach. Setup: `ctl preset play`; show settings (90 s, spots, 3-2-1, spin) are plain params in `config/params.json`.
Robots wear their AprilTags styled as jerseys (blue 10, red 11).

What the show must prove: **nobody is driving** (hands visible), **glass box** (target, path, task on screen),
**it adapts** (ball moved → re-plan), **it fails safe** (cover a tag: it stops; referee touches counted on screen).

## Gates (on the floor, counted)

| Gate | Pass | If not |
|---|---|---|
| Speed | **Done Nov 27:** 1.0 and 1.2 clean, 1.4 fell → play at `max_vx` 1.0–1.1 | — |
| Fence | Wall and corner balls: no tip; a trapped corner ball = referee touch (open: the fence is bent) | Larger `wall_margin_m` |
| Solo show (1 robot) | Show flow W → K → goal → celebration → spots → 3-2-1 runs clean ×3 (1 of 3 Nov 27: 5–1; calibration and camera drops needed restarts) | Fix before robot 2 time |
| Robot 2 G0 | Stops, step test, heading bias < 5° (played Nov 30; R3 and step test still open) | Solo fallback below |
| 1v1 (at `max_vx` ≤ 1.0) | ≥ 2 goals in ≥ 3 of 5 90 s games; 0 falls (10 min on the floor); bumps at walking pace only. Nov 30: 1 goal in the one full game, 2 falls in 3 | Solo fallback below |

**Fallback (decide Wed Dec 2, 8 pm; never upgrade on the day):** one robot plays the same show vs Shrish or the
referee (keeper + dribble, `play` alone uses the vs-human rules), then the 1v1 as film.

## Open threads to Dec 3

**Owner (physical / venue)**
- Field tags fixed to the floor, corners angled so the camera sees them.
- Rigid tag mounts on both robots (red needs ≥ 15 cm, a colour other than blue's).
- Real fence, goals and a bigger field (the current fence is bent).
- Red's touchscreen cable.
- Batteries charged (spares for every slot).
- Rigid, wired overhead camera (phone on USB-C, fixed mount).
- CODA router access for the venue network.

**Software**
- **Stability**: softer turning (keeper fix 3d5917a is sim-only); gate: 10 min on the floor with 0 falls.
- **Fence**: margins and recovery when the ball sits at the fence.
- **Network fallbacks**: CODA router → Stanford Visitor (`robot/visitor.sh`) → own router; scripts in progress.
- **UI closed out**: click / stale-card fixes (cba8d70) need a floor check; faster setup in progress.
- **Keeper**: goal counting, position, a clear mode.
- **BCI exploration** (owner, after the demo): preserved at tag `archive/codex/pupper-bci`.

## Robot 2

Red is cloned, provisioned and played its first matches on Nov 30 ([STATUS](STATUS.md#robot-2-red-tag-11)).
Before the demo it still needs its own DualSense (each robot needs its own R3 stop), a rigid tag mount, `ctl robotcal
red`, and the east/west step test for `eye_yaw_offset_deg` ([RUNBOOK robot 2 block](RUNBOOK.md#robot-2-red-first-motion--shrish-present)).

## Who does what

- **Shrish (owner)**: robot 2, the video (due Dec 2), the stage script, the venue Wi-Fi (RTT p95 ~75–80 ms on CS.Test.PSK Nov 27; campus Wi-Fi was ~200–250 ms),
  the UI pass, rigid jersey tags, balls, room access.
- **Operator** at the laptop (space, Esc). **Referee**: ball, stick, gamepad R3. Robots homed, standing, health green
  before the slot.

## Calendar

Done: robot 2 card Nov 28, first two-robot matches Mon Nov 30. Tue Dec 1 param freeze, 5 run-throughs, venue drill (setup ≤ 8 min). Wed 2 video in,
rehearse ×5, no code, charge. Thu 3 two warm-up goals, demo. **Do not build:** kick policy, commentator, retraining, self-righting.

## Failures on stage

| Event | Action | Line |
|---|---|---|
| Fall | Fallen cutoff drops it (or R3); the match pauses on E-STOP all. On its belly or feet: **G** (Get up, no homing), then P. On its side: lift it out, play on solo or show film | "It cut its own motors." |
| `imu_bad` / tracking lost | App already zeroed it. Wait 3 s, referee checks the tag | "It lost sight of itself, so it stopped." |
| Ball pinned on the fence or in a corner ~3 s / robots tangled | Referee pushes it off the fence toward the middle (stick), counter +1. Sim: corners eat ~26 s of 90; this rule lifts ~1.4 → ~1.9 goals/game ([brain notes](notes/brain.md)) | "Referee touch, that's one." |
| App crash | Bridge stops the robot within 0.25 s; one relaunch (< 10 s), else film | "Laptop goes quiet, robot stops." |
| E-STOP not confirmed | R3 | — |

Never debug on stage. Never press Play twice to hide a fault.

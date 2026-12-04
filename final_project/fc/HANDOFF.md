# Pupper FC handoff

Read this first, then [AGENTS.md](../../AGENTS.md) (rules: git, docs, robot safety). Updated Dec 2, 2026 (night).

## Project

- Two Stanford Pupper quadrupeds play a 1v1 soccer exhibition, live, on Thu Dec 3, 2026 (CS123 final, CODA).
- One laptop process: overhead phone camera → AprilTag field + robot/ball tracking → brain + Coach (roles) → signed
  UDP at 30 Hz → small Pi bridge → each robot's stock RL walker. The operator drives everything from the web UI.
- Robots: `blue` = host `mts`, tag 10; `red` = host `pupper-red`, tag 11 (clone of mts). Owner and operator: Shrish.

## Objectives (in order)

1. **No falls on stage.** Dec 2 `play` shaping: no falls in the last three floor matches (max tilt ≤ 18.4°).
2. **Reliable setup and show from the UI**: Home all → Ready all → Pupper vs Pupper, ~3 min match in a 5-min slot.
3. **Network that just works**: CODA router → Stanford Visitor (auto sign-in) → owner's TP-Link → Tailscale.
4. **Fallback ready**: a film of a good 1v1, then a one-Pupper game (Human vs Pupper tile).
5. ≥ 2 goals per game; nobody visibly driving; fails safe.

## Ground truth (owner, Dec 1 night) — wins over any other doc, note or sim

- **Floor results decide.** The sim is not trusted; it is a quick sanity check only. Get real runs from the owner fast.
- **Field:** the size is per site (the camera fit measures it). Measurements are between **corner-tag centres** (the tag
  centres sit on the field corners). The corner tags are **raised**: `eye_field_tag_height` 0.311 in params.json is
  right. Goal mouth **1.27 m**. Current site (owner-confirmed Dec 1): **3.25 × 2.87 m** between tag centres, mouth 1.27 m (config/field.json). Fit field uses this rectangle (`eye_fit_measured_field` true): the free tag survey mis-sized the field and picked 93° / 2.78 m; the measured fit on the floor Dec 1 night: lens 101.5°, camera 2.48 m (taped 2.46), 2.5 px.
- **Camera:** phone on the **0.5× lens**; the phone's height can be changed as needed.
- **Reversing is allowed** when it does something. The problem was useless forward/back jitter (84 per min Dec 1).
- **Goal target** (≥ 2 per game) stays as is; judged on the floor, not in the sim.
- **Run folders** before Dec 1 night were deleted on purpose (disk space); later runs are in `fc/runs/` on the laptop.
- Ground truth is updated here as the owner gives it.

## Current state (Dec 2 night)

- **Floor (robot), Dec 2:** ten matches; link loss 0 %, RTT p95 ~12 ms (phone on USB, laptop AWDL off with a guard
  daemon: [notes/mac-setup.md](notes/mac-setup.md)). Last match `105229Z`: full 300 s, blue 1–0, no falls, but the ball
  sat by a fence 88 % of the time. Details: [STATUS](STATUS.md#floor-history--robot-blue--mts-red--pupper-red-purple-ball-field-325--287-m).
- **Built after the floor (device-free, not floor-tested):** the fence root cause (body footprint, the dribble ramp
  no longer fed by guard trims, own-end and corner rules, dead mechanisms deleted); Ready's stand retries; E-STOP over
  ssh when no bridge runs; the Pi times out before the laptop; `fc/run.sh camera` finds the robots itself; camera
  reconnect fix. List and evidence: [STATUS "NOT floor-tested"](STATUS.md#since-the-dec-2-floor-session-not-floor-tested).
- **Robots (robot):** Tej staged the bridge start-crash fix (395ecea) on both Dec 2 afternoon and turned power save off
  by hand. Dec 3 changed robot files again (a dead bridge receiver exits; Ready turns power save off; status reports
  both; `net.sh` gained the eduroam login, ca3eac7): **restage both robots** at power-on (owner's OK), then
  `sha_check` MATCH; eduroam test after that (RUNBOOK U21). The laptop app's checkout
  (`~/workspace/cs123`, fc-v1) is current; the app picks it up on its next start. Dec 3 fixes, one at a time:
  RUNBOOK U14-U20.
- **Off / sim only:** `shot_vx` 0, `gait_mode` auto (trot / gallop untested on the floor).
- **UI (device-free + sim, Dec 2 night):** one screen at `/`: STOP ALL / E-STOP ALL, the field, Start / Pause-Resume /
  Restart / End, a robot strip (state, battery, link, every action visible, It fell → Get-up steps) and a Camera card.
  Buttons only (Space / Esc are the stops). Match controls hardened: one match at a time, link or camera loss pauses.
  First floor use: DEMO test 17.
- **Run summary** per robot (ctl prints it): `vx_rev_per_min`, `vx_rev_useless`, `tilt20_frac`, `tilt_max_deg`.

## Test next (floor, in this order)

1. Restart the app from Terminal: `fc/run.sh camera` (no `--venue`). Fit field passes (RUNBOOK step 3).
2. **E-STOP mid-stand** (DEMO test 14), robot on the stand: Ready, E-STOP during the stand → cancelled, never stands.
3. **Fence play** (DEMO test 15): Pupper vs Pupper 5 min with fence balls; no attacker parked > 3 s at a fence ball.
4. **Measure the body** (DEMO test 16) → `brain.py` TUNE `body_half_w` / `body_half_l`.
5. **One screen by buttons** (DEMO test 17), then the **full show** with operator and referee; film one clean 1v1
   for the fallback if none yet.
6. Anything fails: keep the run folder, find the cause in its events.jsonl / video, fix it, re-test. No sim sweeps.

Every change not yet run on the floor, how to check it and where to look when it fails (agents work this list after each
run; the owner only operates): [RUNBOOK "Untested on the floor"](RUNBOOK.md#untested-on-the-floor-built-dec-2-night-check-on-first-use).

Open threads, physical tasks and decisions before Dec 3: **[DEMO.md → Open threads to Dec 3](DEMO.md#open-threads-to-dec-3)**.

## Where to look

| Need | File |
| --- | --- |
| What works, how verified (robot / device-free / sim); what is NOT floor-tested | [STATUS.md](STATUS.md) |
| Plan, owner decisions, the ONE open-threads list (tests, hardware, decisions) | [DEMO.md](DEMO.md) |
| Floor procedure, stops, network card | [RUNBOOK.md](RUNBOOK.md) |
| App, UI, presets, CLI (`fc.ctl`), network commands | [README.md](README.md) |
| Robot side (fcctl, bridge, IMU driver, staging) | [robot/README.md](robot/README.md) |
| Design notes and sim numbers | [notes/](notes/) (brain.md, imu-filter.md, …) |
| Troubleshooting a link drop, bridge death, ball offset, goal stall or strong keeper: Tej's Dec 2 findings, his fixes (incl. unmerged ones on `tej/fc-floor-dec2`) and what fc-v1 did with each | [notes/tej-dec2.md](notes/tej-dec2.md) |
| Dated checkpoint: owners, access (points back here) | `python3 foundation/scripts/session_status.py` |
| Code | `brain.py` (decisions, `shape()` limits), `app.py` (loop, ops, show flow), `eye.py` (camera), `ui/`, `robot/` |

## Principles

- **Root cause, not patches.** Break a symptom down by cause from floor logs, fix why it broke; any stopgap (rate
  limit, hold, hysteresis) is a flag that defaults off.
- **First principles, on the floor.** Find the mechanism in logs, run folders and video → one principled fix → test
  it for real → next. Don't sweep sim variants (Dec 1: hours lost); a sim run is only a quick sanity check.
- **Simplicity.** Deletions over rewrites; reuse what exists; no new layers, modes or params without a measured gain.
  Owner dislikes bloat and preset layering.
- **Adversarial verification.** Don't trust claims (including agents' and docs'): check code and data. Label every
  claim robot / device-free / sim. Say plainly what is untested.
- **Safety first.** Robots never fall or move unexpectedly; Ready never homes; an operator E-STOP never auto-clears.
- **No freeze (owner, Dec 2).** Keep pushing, conservatively, always with a working version; a change gets a floor
  run before it is trusted on stage.
- **Keep the repo clean and current.** Update STATUS on capability changes; close threads in DEMO; no stale docs.
- **Commits are Shrish's**: no AI attribution. Commit to `fc-v1`; `main` always matches it ([AGENTS.md](../../AGENTS.md#git)).

## How to work here

- Orchestrate: focused subagents with disjoint file ownership; Fable for reviews/audits, Opus (high) for building.
  Every safety-path change gets an independent review.
- The owner runs all physical tests; agents prepare software, sim and the exact floor checks.
- Test: `cd final_project && ../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests` before a push;
  everything (no `--fast`, plus `overhead_perception/tests`) before a robot restage
  (a few wall-clock tests fail while the live app loads the Mac: rerun them alone). When robot files change: `fc/robot/stage.sh mts` and
  `fc/robot/stage.sh pupper-red`, then `fc/robot/sha_check.sh` each.
- Communicate with the owner short and plain; explain the "why"; push back when the evidence says so; when the owner says
  "let's talk", discuss — don't build.

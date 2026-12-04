# Tej's Dec 2 floor session: issues found, his fixes, what fc-v1 did with each

> **Status:** Tej's Dec 2 floor findings, his fixes and what `fc-v1` did with each, written Dec 3, 2026. **Historical record, still the first place to look** when one of these symptoms returns. His branch is now the tag `archive/tej/fc-floor-dec2` (restore: `git branch tej/fc-floor-dec2 archive/tej/fc-floor-dec2`).

Tej ran 1v1 matches with both robots on Dec 2 (~12:45–5:00 pm PT, his MacBook Air, orange ball). His code is on branch
**`origin/tej/fc-floor-dec2`** (do not delete it; it is a teammate's branch). This note is for troubleshooting: when one
of these symptoms comes back, start here. Open threads still live only in [DEMO.md](../DEMO.md); floor checks in
[RUNBOOK "Untested on the floor"](../RUNBOOK.md#untested-on-the-floor-built-dec-2-night-check-on-first-use).

Commits on his branch (base: fc-v1 860bab4):

| Commit | What | On fc-v1? |
| --- | --- | --- |
| `ae351a8` | bridge: define `legs_off_now` before the UDP thread starts | yes, as `395ecea` |
| `dd5fe29` | Desk View camera (`--camera "Phone (2) Desk View"`, AVFoundation reader) | no |
| `7793a92` | 0.5x ultra-wide lens via the private per-app framing setting | yes, as `085bd07` (without the Desk View context) |
| `89e6a91` | brain: blind-goal hold fix, goal_clear / aggression / opp_gap, weaker goalie, stalemate clear | blind-goal part only (`912ee42`) |
| `5abd6dc` | config: orange ball range, `field.json` ball_radius 0.103, `eye_fit_measured_field` false | orange range only, as the orange profile (`9d4dea9`) |

To try one of his unmerged pieces on the floor: `git show <commit> -- <file>` and apply that part alone, behind a
setting that defaults to off (root causes first; stopgaps only as off-by-default flags).

## 1. "READY RAN, NO LINK" on both robots: the bridge died on its first packet

- **Found:** `8e47eaf` (Shrish) called `legs_off_now()` from every ack in `udp_loop` but defined it after `thread.start()`.
  The app already sends at 30 Hz, so the first packet raised `NameError`, the UDP thread died, the process stayed up
  deaf: 0 acks, Recv-Q full (212288 bytes).
- **His fix:** move the definition above the thread start. Staged on both robots with his approval (MATCH, 48 files).
- **fc-v1:** kept (`395ecea`). Root cause also fixed (`6ac5b2a`): a dead UDP thread now exits the bridge (code 1,
  `[bridge] FATAL udp thread died`), and a test sends packets before the bridge is up. RUNBOOK U18.
- **If it recurs:** `bridge.log` on the Pi; the robot card says "Bridge stopped: ...".

## 2. Link drops paused the match (three causes plus a start-up fault)

- **A, robots: Wi-Fi power save on.** Pi → router 187 ms (blue) / 323 ms (red), peaks ~1 s.
  His fix, by hand on both: `sudo iw dev wlan0 set power_save off` and `nmcli con modify preconfigured
  802-11-wireless.powersave 2` (red → router 12 ms; held across a reboot on blue).
  **fc-v1:** made permanent (`7f297c6`): provision drop-in for every profile, Ready turns it off, status and the card
  report it; `net.sh add` writes powersave=2. RUNBOOK U19. A re-flashed robot without provision loses it.
- **B, Mac: AWDL on** (wireless Continuity Camera). His fix: phone on USB, `sudo bash fc/tools/awdl_guard_install.sh`
  (AirDrop / Universal Control / Sidecar off until uninstalled). Already known: [mac-setup.md](mac-setup.md).
- **C, Mac: a large download** (his `ms_stage2.py`, ~116 Mbit/s) filled the router queue: Mac → router 134 ms → 4.7 ms
  once paused; then 60 s of play with 0 disconnects. Not a code issue: nothing heavy on the laptop or its network
  during a match.
- **Start-up fault:** `fcnet resolve auto` failed for a moment, the app fell back to Tailscale addresses while
  Tailscale was stopped on that Mac: 11870 packets, 0 acks. His workaround: always type
  `--udp-host blue=10.5.6.112 --udp-host red=10.5.6.37`. **Rejected** (a hand command, and addresses change).
  **fc-v1 root fix** (`469a5c3`, `4ff1036`): each robot has a ranked list of addresses; packets go to the best one that
  acked recently, and with no acks the link tries them all and moves back when a better one answers. RUNBOOK U20;
  `/state` `link.<robot>.candidates`; off: `FC_LINK_PROBE=0`.
- **Context for his numbers:** his camera frame age was p50 0.25 s against our 0.15 s, so his runs carried more lag
  than ours; several of his other findings (sections 4–5) were measured under that lag.

## 3. Orange ball tracked ~4 cm off centre

- **Found:** (1) the app ran with `field.json` ball_radius 0.089 (purple) for an orange ball measured at 0.107 m
  silhouette; the outline fit searches 0.85–1.15x the expected radius, so it locked onto the inner seam ring
  (17 px ≈ 4 cm off). (2) The orange range came from one picked pixel and covered 56 % of the ball, missing the shaded
  rim, which breaks the inner-circle rejection.
- **His fix:** `field.json` ball_radius 0.103 and orange range `[6,150,120]..[21,255,255]` (91 % of the ball; an S floor
  of 130 pulled in a 34,000 px non-ball area). Offline the detector was then ~1 cm from the silhouette centre.
- **fc-v1:** his orange range kept as the orange profile (`config/ball_profiles.json`, radius 0.103); purple stays
  active (owner decision, DEMO (c)4). Root fixes: the active profile is the only source of the ball radius (`9d4dea9`);
  Pick colour widens its S/V floors to cover the shaded rim without spilling into other things (`62c3ae7`,
  `FC_BALL_WIDEN=0` off) and refuses the other ball's colour. RUNBOOK U16, U17.
- **Trap he found (still true):** the app keeps ball profiles in memory and writes them back on every ball action
  (Purple / Orange, Pick colour, `ball.use`). Edit the files only with the app stopped, or restart right after.

## 4. Robots stopped near the goals with space left

- **Found (11 match logs):** the 1v1 "blind at a goal → hold" rule called a tag or ball unseen when older than
  `pose_turn_s` 0.3 s, but whole frames were often that late (frame age p50 0.25, p90 0.38, p99 0.57 s). 81 % of holds
  were a late whole frame, not a hidden tag; the hold fired on 24 % of ticks near a goal (723 spells, ~61 s).
- **His fix:** `_hidden`: a fix is hidden only if it is more than `pose_turn_s` older than the newest fix in its frame,
  or the whole frame is older than `blind_goal_s` 0.6 s. Log replay: 24 % → 0.9 %.
  **fc-v1: kept** (`912ee42`, test `test_blind_goal_hold_ignores_a_late_whole_frame`). On our runs the wrong calls were
  3.0 %. RUNBOOK U15.
- **Also in his commit, held (not on fc-v1):** `goal_clear_m` 0.08 → 0.05 (targets 0.23 m from posts/nets), `aggression`
  0.75 → 1.0 and `opp_gap_m` 0.06 → 0.03 in play/gallop (robot centres 0.39 m apart instead of 0.42). Held because
  they were tuned while the late-frame hold was freezing robots; re-judge on the floor with the hold fix in.
- **Second cause, not fixed by anyone:** at the attacked goal the robot guard holds the attacker 0.28–0.35 m from the
  keeper while the ball sits dead at the post (run 233857Z, red at (−1.49, −0.84), t 68–81 s). See section 6.

## 5. Goalie too good

- **His fixes:** `gk_lag_s` 0.35 → 0.6 (keeper plays the ball of 0.6 s ago) in play/gallop; and an own-goal speed cap
  (`own_goal_slow_m` 0.6, TUNE `own_goal_vmax` 0.35 m/s, `_own_goal_cap`) for any robot within 0.6 m of its own goal
  line. No sim measurement (floor only).
- **fc-v1:** `gk_lag_s` held at 0.35 on Dec 2; **0.6 since Dec 3** with `gk_commit` 0.7 (owner: keeper still too good, DEMO (c)5). Own-goal cap **rejected**: a second way to
  weaken the keeper, and it also slows a robot's own clearances near its goal.
- **If the keeper is still too strong:** `gk_commit` down (commits later), then `gk_lag_s` up; both live-settable.

## 6. Stalls by a goal, including the ball dead at the post

- **Found:** both robots and the ball still by one goal; play stopped. The longest stall (run 20261203T000908Z,
  t 34–46 s) was a ball dead at the post with the keeper on the field side.
- **His fix:** Coach stalemate clear (`Coach._stall`, `_stall_watch`, `Brain._stall_move`, `_spin_r`; settings
  `stall_s` 2.0, `stall_wz` 2.0, TUNE `stall_*`): ball within 0.6 m of a goal line, both robots within 0.5 m of it,
  nothing moving > 0.1 m for 2 s → attacker backs 0.35 m away; defender steps in, waits until the attacker is clear,
  spins on the spot at 2 rad/s for ≤ 1.5 s or until the ball moves 0.25 m; cooldown 3 s. Tests `test_stall.py`.
  Deliberately does not fire for the post case (the spin would push the ball into the mouth). Never run on the floor
  (unknowns: how far the spin sends the ball, tag decoding during a 2 rad/s spin, tilt).
- **fc-v1:** **rejected** as a patch (~12 settings and a fast spin next to the goal, for 2 short stalls in our 13 Dec 2
  matches, skipping the worst case). **Open** (DEMO (f)6): the principled fix is that the keeper clears a dead ball
  near its goal, approaching from the goal side. Needs floor evidence first: does it still happen with the blind-goal
  fix in?

## 7. Coach behaviour (his explanation; nothing changed)

- Exactly one attacker (ball owner, or first to a loose ball; 1.5 s hold, 0.4 s hysteresis) and one defender, which
  stands `jockey_m` 0.75 m goal-side on the ball–goal line and becomes the keeper near its goal.
- Why play looks dull: no duels, the defender stands on the shot line, `shot_vx` 0 (shots off, never floor-tested).

## 8. Desk View camera and the field fit

- **His work:** Desk View camera support (`dd5fe29`; 1920x1440, 25 fps, corner-tag fit 5.15 px). Needs
  `pyobjc-framework-AVFoundation` + `pyobjc-framework-libdispatch`; use the exact phone name ("desk view" alone also
  matches the Mac's own Desk View). The eye still models a centred lens, so the fit is poor.
  **fc-v1:** rejected for the demo (5.15 px against our 2.5 px); revisit only with a Desk View camera model.
- **His config:** `eye_fit_measured_field` false, because at his site the corner tags formed a trapezoid
  (~3.2 / 3.0 x 2.7 m) and the measured fit was rejected at 10.2 px (free fit 1.17 px). **fc-v1:** not taken: that is
  one site's setup, and a trapezoid means the tags had moved from the measured 3.25 x 2.87 rectangle. If the measured
  fit is rejected on the floor, re-measure and re-place the corner tags first.

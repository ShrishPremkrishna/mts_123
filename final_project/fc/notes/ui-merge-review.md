# UI branch: merge review for the main FC agent (Nov 25, 2026)

**Purpose:** audit this branch and decide what lands on `fc-v1`. Nothing has been pushed or merged. This note is
review material: it lives in its own last commit, so drop that commit when merging.

- Branch `claude/project-ui-handoff-review-e93f45` (worktree `.claude/worktrees/project-ui-handoff-review-e93f45`),
  forked from `fc-v1` at `7418baf`.
- 6 commits, listed below. `fc-v1` has since gained 6+ commits (IMU v3, push_side, floor calibration, dribble).
- `git merge-tree HEAD origin/fc-v1` **merges clean**. Auto-merged overlap: `play.py` and `STATUS.md`.
- Ask from the user: a clean, simple, working, intuitive UI for the Dec 3 demo, built from primitives. Every
  button is one deterministic backend operation that agents can read and run.

## Verify it yourself (from `final_project/`)
```bash
../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests
fc/run.sh                                                       # http://127.0.0.1:8800/ : home
fc/run.sh camera --video synthetic --no-link --dry-run-ops      # Play with the synthetic field camera
python -m fc.ctl ops                                            # the operation list + availability
```

**Branch alone:** 201 fc tests pass.

**Branch merged with `origin/fc-v1` (at `a68b00f`), in a throwaway worktree:** 436 pass, 1 fails:
`test_eye.py::test_tracks_robot_and_never_stalls_for_an_absent_one`.
- It **also fails on plain `origin/fc-v1`** and passes on this branch, so it comes from the new `fc-v1` commits.
- Suspect, not verified: `8fefa4b` (new ball colour range vs the synthetic pink ball).

**Screenshots:** [play-screenshots/](play-screenshots/), all from real runs: sim and synthetic camera.

## Commits, in dependency order

| # | Commit | What | Depends on | Risk |
|---|---|---|---|---|
| 1 | `c11f110` | `fc/ops.py` operation registry; `GET /api/ops`, `POST /api/op`, `GET /api/config`, `/state?lite=1`, `/state.avail`, `/state.schema`; `fc.ctl ops` / `op` | — | low; request layer only |
| 2 | `70d52df` | UI kit (`ui/kit/*`) + new `ui/play.html`; `/kit/<name>.(css\|js)` route; `play_state robots[id].ready`; merged ALL ROBOTS E-STOPPED banner | 1 | medium: replaces the Play screen |
| 3 | `8126057` | Home `ui/home.html` at `/` (Play / Simulation / Test bench); `/play` = match screen; `app.source` op restarts the process with the other `--source` | 1, 2 | medium: process re-exec |
| 4 | `a1cdcc8` | `play.setup_step()` → `/state play.robots[id].setup` (next setup step); one read-only `fcctl status` per robot when the camera source starts | 1–3 | medium: ssh at startup |
| 5 | `c69d4f4` | `ui/kit/feeds.js`: robot camera slot (real `/cam/<id>.jpg` when `cam_url` is set, rendered robot's-eye view in sim); 1/2 swap into the big view | 2 | low (UI only) |
| 6 | `95fa132` | README Screens section, RUNBOOK line, STATUS row, `notes/ui-handoff.md` rewrite, screenshots replaced | 1–5 | docs |

**Partial merges that make sense**
- **#1 alone** gives agents and `ctl` the registry with no UI change. The old `play.html` keeps working on it (checked in a browser).
- **#1–#2** is the new match screen without home or mode switching. `/` would still need to serve `play.html`: in #3 the route changes.
- **#5** needs #2.

## Behaviour changes to check (outside the UI)
1. **Legacy `/action pause` is strict**, no longer a toggle: pausing while paused returns 400.
   - `test_flow_match_kickoff_pause_touch_variant` was updated for this.
   - Old play.html sent `play` to resume, so it is unaffected; `ctl` never used `pause`.
2. **`/action` gains `play_here` and `start_now`.** `play` keeps its old combined meaning.
3. **E-stop with an unknown robot id via `/api/op`** still e-stops everyone (as before) and adds a `warnings` entry. The legacy `/action estop` is unchanged.
4. **`/` now serves the home screen and the match screen moved to `/play`.**
   - The RUNBOOK line is updated.
   - Check anything else that opens `/` expecting the match screen: projector bookmarks, `fc/run.sh` messages.
5. **Camera source start runs `robot_op status` once per active robot with a host** (`App.start`, commit 4).
   - It shows in `ops[rid]` and the run log, like pressing status.
   - **Decide if you want this:** each status spawns a rosq probe on the Pi (2–8 s, one DDS participant).
   - To remove it, delete the 4 lines in `App.start`. The card then says "Check" until pressed.
6. **`stop` / `bridge_start` / `bridge_stop` ops now forget `robot_phase`** (unknown until the next status).
   - The setup button then shows "Check", never a stale "Ready".
   - Dry-run keeps the phase.
7. **`app.source` re-execs `fc.app`** (`os.execv`, same PID) with the original argv minus `--source`.
   - It is refused while `mode != idle` or any robot op is running.
   - Before the exec it calls `App.close()`, which stops, zeroes the link and closes the eye and the cams.
   - A run log in flight cannot exist (mode must be idle), but please confirm the recorder and run-log
     threads have nothing pending at idle.
8. **`safety_banners`**: one merged banner only when every active robot is latched, confirmed and not `by == robot`. Unconfirmed and robot-caused e-stops stay per robot, which is tested.
9. **`play_state` additions**: `robots[id].ready` (green light and, on a real robot, `phase == "ready"`) and `robots[id].setup`.
10. **`/state` additions**: `schema: 2` and `avail` (about 30 small entries).
    - Measured in sim: `availability()` 0.004 ms; `state()` 0.21 ms (lite 0.20 ms) under the lock.
    - JSON size: 10.9 KB full vs 5.0 KB lite. The new UI polls `?lite=1` at 10 Hz.

**Not touched:** `tick`, the loop, `link.py`, `brain.py`, `eye.py`, `sim.py`, `fc/robot/*`, configs and presets.

## Audit checklist (what I would look at first)
- **`ops.py` handlers.** They are thin wrappers around existing App methods.
  - Confirm each op's safety class and its `ask` text.
  - `robot.ready` requires `confirm: true` exactly as `/robot` does. It does **not** carry `ctl ready`'s `--home`
    gate; the UI instead shows "Home legs" with a stand warning, and never Ready on an unknown phase.
- **`setup_step()` mapping (play.py) vs `robot/readiness.py` phases.**
  - Is "standing → Start link via `robot.ready`" what `fcctl ready` does from standing?
  - Is "starting → Check" right?
- **Key handling (`kit.js` `bindKeys`).** Space and Esc are capture-phase and win over dialogs; Esc also closes an open dialog. Other keys are ignored while a dialog is open.
- **`/kit/` route.** Regex-limited to `[\w-]+.(css|js)` under `ui/kit`; traversal is tested to return 404.
- **No CORS / origin change.** `/api/op` goes through the same `_post_allowed` JSON + same-origin check as the other POSTs.

## Not verified / known gaps
- None of this has run on mts, the phone camera or the projector.
- The real setup sequence (Check → Home legs → Stand up → Ready, Re-arm) was seen only with injected phases and `--dry-run-ops`.
- Onboard cameras: the slot works; `camstream.py` has never run on a Pi. Measure heat and link RTT before setting `cam_url`.
- `/ops` (test bench) still has the old look. Some backend health strings are CLI-flavoured ("link off (--no-link)").
- `index.html` still uses the legacy routes, which is intended. Over time `ctl`'s workflow commands could call `/api/op`.

# Jersey plate: tag-free robot pose (design, Nov 24 2026)

**Why:** looks. An AprilTag on the robot reads as a lab rig; a two-colour plate reads as a team jersey.
**Status:** software only, device-free tests (drawn pictures, synthetic camera) plus a replay of two Nov 25 runs
(blue plate found as one patch in 121/159 tag-seen frames, ~145 cm², centre 0.3-0.5 cm from the tag centre; no
lime band there yet, so heading is untested on real frames). Not run live. The tag stays the default (`eye_marker` `tag`).

## Idea

The overhead camera finds two flat colour patches on the robot's plate (same mount and height as the tag,
`eye_tag_height`): a **team patch** (blue robot: blue) at the back and a **front band** (lime) at the nose.
Position = back-patch centre shifted along the heading; heading = back centre → front centre. Both centres are
projected to the plate's height first (the camera is oblique), so geometry checks are in metres, not pixels.
Team colour tells the two robots apart. RoboCup's small-size league tracks robots the same way.

Considered and dropped (Nov 24 discussion): fully markerless (shape/legs/learned keypoints; front/back flips,
two identical robots, no tag-free training data, 2-4 days before freeze) and restyling the tag (little gain).
`overhead_perception/fieldcam/team_colors.py` (Nov 20) has the same recipe with fixed colours and pixel-space
checks; fc does not edit fieldcam, and needs calibrated colours, crops and metre-space checks, so `fc/jersey.py`
is new and borrows its uniqueness rules.

## Colours (measured, `python -m fc.tools.jersey_colors`)

64 frames from 16 runs (Nov 23-25) + a live frame. Rare at plate size: cyan, violet, lime. Present: yellow
(goal frames H 27-32), magenta (ball H 154-160), blue (today's tag plate H 105-111), red/orange (carpet stripes,
H 0-19, everywhere, thin), green (robot's own part, H 73). Pick: **back = blue** (today's plate), **front =
fluorescent lime that leans green** (H ~35-50; plain neon yellow is H ~30 = the goals). Red for robot 2 is risky
(carpet); decide with swatches when robot 2 exists. Re-run the tool at the venue.

## Plate

V1 validation needs no new plate: today's blue plate with the tag, plus matte lime tape or card (~4-5 cm deep,
full plate width) across its front edge, flat and not covering the tag. Set `eye_jersey_front_m` to the measured
distance from the centre of the blue that is left to the centre of the band (band on the plate's front edge of a
12 cm plate: ~0.06). `eye_marker both` then reports jersey vs tag error on every frame (`/state` eye.jersey,
`ctl jerseycal --show`, run summary `jersey`) and suggests `eye_jersey_offset_x` / `eye_jersey_yaw_offset_deg`.
For the demo, cover the tag with blue card.

Seen on real frames: the robot's face screen is a second blue blob (~45 cm², ~13 cm ahead of the plate), so with
several candidates the clearly biggest blue patch wins (`BIGGER`). The robot's green part (H ~73) is outside the
lime range.

## Software (all behind `eye_marker`; `tag` = exactly today's behaviour)

| Piece | Where |
|---|---|
| Detector: colour masks → filled blobs (a ring around the tag counts as one patch) → metre-space area and back→front distance checks → one unambiguous pair or nothing | `fc/jersey.py` |
| Eye hook: crop around the last sighting (full res), half-res whole-field search when lost; `tag` / `jersey` / `both`; per-robot error stats; drawn on `/frame.jpg` | `fc/eye.py` |
| Params (live): `eye_marker`, `eye_jersey_front_m` (back→front centre distance, 0.09), `eye_jersey_offset_x`, `eye_jersey_yaw_offset_deg` | `config/params.json` |
| Colours: `config/jersey_colors.json` (defaults in `jersey.py`); `ctl jerseycal front\|team X Y`, Alt-click on `/ops` = front, Alt+Shift-click = team | `app.py`, `ctl.py`, `ui/index.html` |
| Synthetic camera draws the plate (ring around the tag + lime band) | `fc/eye.py` SyntheticSource |

No pose → no observation (the robot goes stale and stops, as with a covered tag): the "cover it, it stops" demo
beat still works by covering the plate.

## Handoff (Nov 25): parked, not merged

Work is on branch `claude/pupper-fc-vision-localization-df6bff` (worktree
`.claude/worktrees/pupper-fc-vision-localization-df6bff`), one commit on top of `fc-v1` 7cd07fd. Not merged; the app
running from the main checkout does not have it. Default `eye_marker` = `tag`, so merging changes nothing on the
floor until the marker is switched. Tests: `.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests` (443 passed).

**Before the floor (no robot):**
1. Merge: in the main checkout, `git merge claude/pupper-fc-vision-localization-df6bff` (resolve if `fc-v1` moved;
   the touched shared files are `eye.py`, `app.py`, `ctl.py`, `ui/index.html`). Rerun the tests.
2. Optional rehearsal: `python -m fc.app --source camera --video synthetic --no-link --dry-run-ops`, then
   `python -m fc.ctl set eye_marker=both` and `python -m fc.ctl jerseycal --show`: blue jersey seen ~1.0, yaw error p95 < 5°.
3. Buy or cut matte lime that leans green (not neon yellow). Optional: with the app running live,
   `python -m fc.tools.jersey_colors http://127.0.0.1:8800/view.jpg` with the swatch on the field: lime should stay near 0 big blobs.

**On the floor (robot on the stand or standing, app restarted after the merge):**
1. Tape the lime band across the front edge of the blue plate (full width, ~4-5 cm, flat, tag uncovered). Measure
   the distance from the centre of the remaining blue to the band centre; `ctl set eye_jersey_front_m=<m>` (~0.06).
2. `ctl set eye_marker=both`. On `/ops`, Alt-click the lime band, Alt+Shift-click the blue (saved to
   `config/jersey_colors.json`). `/frame.jpg` draws a white line from the blue centre to a green dot on the band.
3. `ctl jerseycal --show` with the robot still, then a few `push_ball` runs (the tag still drives). Each summary has
   a `jersey (both)` line.
4. **Pass:** jersey seen ≥ tag seen, heading error p95 ≤ 5°, position error p95 ≤ 3 cm, 0 flips. Then
   `ctl set eye_jersey_yaw_offset_deg=<suggest> eye_jersey_offset_x=<suggest>`; keep them in params.json or a preset.
5. Tag-free: cover the tag with blue card, `ctl set eye_marker=jersey`, repeat the pushes; cover the whole plate by
   hand mid-run: the robot must stop (stale pose), as with a covered tag.

**If it fails:** `jersey seen` low → recalibrate colours (Alt-clicks), check glare on the tape, check
`eye_jersey_front_m`. Flips or no heading → a second lime or blue blob near the plate (look at `/frame.jpg`); the
face screen is handled by the biggest-patch rule. Back to the tag any time: `ctl set eye_marker=tag`.

**Open:** robot 2's team colour (red fights the carpet stripes; try swatches); two robots touching may share a
front band (not handled; one robot only so far); the printable plate template was not made (not needed for this
test); the `seen_frac` run metric counts poses under 1 s old, so it overstates per-frame detection for tag and jersey alike.

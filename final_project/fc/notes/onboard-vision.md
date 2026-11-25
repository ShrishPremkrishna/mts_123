# Onboard vision: can the robot replace the field camera? (Nov 24, 2026)

Exploration, not in the demo plan. Question: run the field camera's job (ball + robot pose in field
coordinates) on the Pupper's own front fisheye and Pi 5, so the tripod and most tags can go.

## What is known (source checks, mts read-only probe Nov 24 23:34)

- **Seam:** the brain only consumes `World` (ball x,y; robot poses in field coordinates, `core.py`). An
  onboard eye that produces the same `World` leaves brain, link, bridge and UI unchanged.
- **Camera:** IMX296 global shutter, 1456×1088 @ 60 fps, ~220° double-sphere fisheye, calibrated at
  1400×1050 (`follow_me_pupper/robot/camera_params.yaml`). Mounted ~0.16 m above the floor, pitched up 10°:
  it sees the horizon over ~200°. Only **~4 px per degree** at the centre (the overhead camera has ~27).
- **Pi software already present:** OpenCV 4.11 with AprilTag 36h11 (as `fieldcam`), picamera2, HailoRT 4.20 + TAPPAS.
- **Hailo-8 is off:** `dtparam=pciex1=off` (Nov 24 heat change, [robot/README.md](../robot/README.md)). Re-enabling
  needs a reboot and adds heat (idle was ~57 °C, 61.5 °C with the stack up).
- **Prior art (Tej, Nov 16–20):** ball range from angular size, `R / sin(rho)`, needs no camera height
  (1 cm error at 0.5 m in sim). Colour-only detection was fooled by a blue chair, a cabinet and daylight
  (`vendor/tej_u6/.../gemini_pupper/docs/kick-ball.md`).

## Device-free results (`robot/onboard_probe.py`)

- Remapped views are geometrically right on real Nov 16 frames (straight verticals, level horizon); the
  "≈1 m" ball measures 1.06 m by hand from its angular size.
- **Tag range ≈ 10 × tag size** (synthetic render through the lens model, blur σ 1 px, JPEG):
  0.10 m → 1 m, 0.15 m → 1.5–2 m, 0.20 m → 2.5 m, 0.30 m → 3–3.5 m, range error ≤ 5 %. Upsampling does
  not help (lens-limited). Real optics and motion blur will be worse: an upper bound.
- Laptop: 18 ms/frame on one thread (remap 4, tags 7, ball 3). Pi 5 guess 3–4× slower → 15–25 fps. Unmeasured.
- **Risk:** purple thresholds on the pink-cast carpet frames (no purple ball in them) still gave one false
  ball at 3.3 m after the height and range gates. Needs the real ball and floor.

## Design if it works

Tags on the goal back walls / fence (known field poses; one tag sighting = full pose via PnP), the ball by
colour + height gate, dead reckoning (commanded velocity × measured gains, gyro yaw) between sightings.
Field diagonal ~3.5 m → goal tags need ~0.30 m black squares (or more tags so one is always ≤ 2 m).
The opponent robot needs a marker or a Hailo detector; stages 1–3 are solo. A rear camera mainly helps the keeper.
**Cheapest useful step:** fuse onboard goal-tag poses into the existing eye when the overhead camera loses the
robot's own tag (today's top failure), and use onboard ball range for the final approach.

## Physical test (one session, ~30 min; Pi free; no motion until step 3)

Copy only the probe: `scp fc/robot/onboard_probe.py mts:~/fc-v1/robot/`. Print 36h11 tags as large as possible
(A3 → ~0.25 m black square), measure the black square, tape one upright on a box.

1. Static: `ssh mts python3 ~/fc-v1/robot/onboard_probe.py --serve 8091 --tag-size <m>`, open `http://<pi>:8091/`.
   Ball and tag at 0.5 / 1 / 1.5 / 2 / 2.5 / 3 m, straight and at ±60°; tape vs reported range. If the ball is
   missed, tune `--ball-hsv` from the saved `*_views.jpg` (HSV of the ball vs carpet).
2. Load: 5 min with the stack up. Read `fps`, `ms_mean`, `temp_c`; check `fcctl.sh status` latency is unchanged.
3. Motion (operator drives with the gamepad): trot past ball and tag at 1–2 m, auto exposure, then
   `--exposure-us 3000 --gain 8`.

**Go if:** ball ≥ 2.5 m and an A3 tag ≥ 3 m static, ≥ 15 fps at < 75 °C, and both still seen in ≥ 80 % of
frames while trotting. **Else:** onboard only for close-range ball and as a tag-pose fallback.

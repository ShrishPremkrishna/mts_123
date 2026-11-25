"""Jersey plate detector on drawn pictures (no camera): 4 px per cm, plate seen from straight above."""
import importlib.util
import math

import pytest

HAVE_CV2 = importlib.util.find_spec("cv2") is not None
pytestmark = pytest.mark.skipif(not HAVE_CV2, reason="needs OpenCV (.venv-fc)")
if HAVE_CV2:
    import cv2
    import numpy as np

    from fc import jersey

PX_M = 400.0            # px per metre
BLUE = (200, 90, 30)     # BGR, H ~107
LIME = (40, 230, 160)    # BGR, H ~42
PINK = (180, 60, 250)    # BGR, ball, H ~160


def to_world(uv):
    return np.asarray(uv, float).reshape(-1, 2) / PX_M


def carpet(w=800, h=600, seed=0):
    rng = np.random.default_rng(seed)
    img = np.clip(rng.normal(70, 12, (h, w, 3)), 0, 255).astype(np.uint8)
    for y in range(20, h, 90):   # thin saturated orange-red carpet stripes
        cv2.line(img, (0, y), (w, y + 15), (30, 70, 200), 2)
    return img


def rect(img, centre_m, yaw, fwd_m, half_len_m, half_wid_m, colour):
    """Filled rectangle on the robot centre line: centre fwd_m ahead of centre_m along yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = centre_m[0] + fwd_m * c, centre_m[1] + fwd_m * s
    pts = [(cx + a * half_len_m * c - b * half_wid_m * s, cy + a * half_len_m * s + b * half_wid_m * c)
           for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    cv2.fillConvexPoly(img, np.int32(np.round(np.array(pts) * PX_M)), colour)


def plate(img, centre_m, yaw, tag_hole=False, front=True):
    """Back patch 12 x 10 cm centred on centre_m; lime band 4 x 12 cm whose centre is 9 cm ahead."""
    rect(img, centre_m, yaw, 0.0, 0.06, 0.05, BLUE)
    if tag_hole:
        rect(img, centre_m, yaw, 0.0, 0.035, 0.035, (255, 255, 255))
        rect(img, centre_m, yaw, 0.0, 0.025, 0.025, (0, 0, 0))
    if front:
        rect(img, centre_m, yaw, 0.09, 0.02, 0.06, LIME)


def find(img, **kw):
    return jersey.find(img, jersey.DEFAULT_TEAMS["blue"], jersey.DEFAULT_FRONT, to_world, **kw)


@pytest.mark.parametrize("yaw_deg", [0, 33, 90, 180, -135, -60])
def test_pose_from_plate(yaw_deg):
    img = carpet()
    plate(img, (1.0, 0.75), math.radians(yaw_deg))
    s = find(img)
    assert s is not None
    x, y, yaw = jersey.pose(s, offset_x=0.0, yaw_offset=0.0)
    assert math.hypot(x - 1.0, y - 0.75) < 0.01
    assert abs(math.degrees(math.remainder(yaw - math.radians(yaw_deg), 2 * math.pi))) < 3


def test_offsets_move_the_body_centre_and_heading():
    img = carpet()
    plate(img, (1.0, 0.75), 0.0)
    x, y, yaw = jersey.pose(find(img), offset_x=-0.02, yaw_offset=math.radians(7))
    assert abs(math.degrees(yaw) - 7) < 3
    assert math.hypot(x - (1.0 - 0.02 * math.cos(yaw)), y - (0.75 - 0.02 * math.sin(yaw))) < 0.01


def test_tag_inside_the_back_patch_still_gives_its_centre():
    img = carpet()
    plate(img, (1.0, 0.75), math.radians(20), tag_hole=True)
    x, y, _ = jersey.pose(find(img), 0.0, 0.0)
    assert math.hypot(x - 1.0, y - 0.75) < 0.01


def test_no_front_band_no_pose():
    img = carpet()
    plate(img, (1.0, 0.75), 0.0, front=False)
    assert find(img) is None


def test_lime_at_the_wrong_distance_is_not_a_front():
    img = carpet()
    plate(img, (1.0, 0.75), 0.0, front=False)
    rect(img, (1.0, 0.75), 0.0, 0.30, 0.02, 0.06, LIME)   # 30 cm ahead: a goal frame, not the band
    assert find(img) is None


def test_two_fronts_at_the_right_distance_is_ambiguous():
    img = carpet()
    plate(img, (1.0, 0.75), 0.0)
    rect(img, (1.0, 0.75), math.pi, 0.09, 0.02, 0.06, LIME)   # a second band behind
    assert find(img) is None


def test_two_plates_of_the_same_team_is_ambiguous():
    img = carpet()
    plate(img, (0.6, 0.5), 0.0)
    plate(img, (1.4, 1.0), 1.0)
    assert find(img) is None


def test_ball_and_thin_blue_line_are_ignored():
    img = carpet()
    plate(img, (1.0, 0.75), math.radians(-30))
    cv2.circle(img, (int(1.25 * PX_M), int(0.75 * PX_M)), 36, PINK, -1)      # ball touching the robot
    cv2.line(img, (50, 500), (750, 520), BLUE, 3)                              # a long thin blue thing
    x, y, _ = jersey.pose(find(img), 0.0, 0.0)
    assert math.hypot(x - 1.0, y - 0.75) < 0.01


def test_crop_offset_and_scale_map_back_to_full_frame_pixels():
    img = carpet()
    plate(img, (1.0, 0.75), 0.5)
    full = find(img)
    crop = img[200:500, 250:550]
    s = find(crop, offset=(250, 200))
    assert np.allclose(s.back_uv, full.back_uv, atol=0.5) and np.allclose(s.front_uv, full.front_uv, atol=0.5)
    small = cv2.resize(img, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    h = find(small, scale=0.5)
    assert np.allclose(h.back_uv, full.back_uv, atol=2.0)


def test_red_team_ranges_wrap_around_hue_zero():
    img = carpet()
    rect(img, (1.0, 0.75), 0.0, 0.0, 0.06, 0.05, (30, 20, 210))   # red back patch (H ~178)
    rect(img, (1.0, 0.75), 0.0, 0.09, 0.02, 0.06, LIME)
    s = jersey.find(img, jersey.DEFAULT_TEAMS["red"], jersey.DEFAULT_FRONT, to_world)
    assert s is not None and abs(jersey.pose(s, 0.0, 0.0)[2]) < math.radians(3)


def test_colour_ranges_round_trip_through_json(tmp_path):
    p = tmp_path / "jersey_colors.json"
    cols = {"front": [{"lo": [35, 120, 90], "hi": [55, 255, 255]}], "teams": {"blue": jersey.DEFAULT_TEAMS["blue"]}}
    jersey.save_colors(p, cols)
    got = jersey.load_colors(p)
    assert got["front"] == cols["front"] and got["teams"]["blue"] == jersey.DEFAULT_TEAMS["blue"]
    assert got["teams"]["red"] == jersey.DEFAULT_TEAMS["red"]   # defaults fill what the file lacks
    assert jersey.load_colors(tmp_path / "missing.json")["front"] == jersey.DEFAULT_FRONT


def test_thin_blue_border_around_a_tag_crossed_by_a_stripe():
    """Today's plate: a ~1 cm blue border around the tag. Thin, so it must be filled before the
    stripe-erasing step, or the border is erased with the stripes."""
    img = carpet()
    cv2.line(img, (300, 280), (500, 320), (30, 70, 200), 3)   # carpet stripe under the plate
    rect(img, (1.0, 0.75), 0.3, 0.0, 0.045, 0.045, BLUE)
    rect(img, (1.0, 0.75), 0.3, 0.0, 0.035, 0.035, (255, 255, 255))
    rect(img, (1.0, 0.75), 0.3, 0.0, 0.025, 0.025, (0, 0, 0))
    rect(img, (1.0, 0.75), 0.3, 0.07, 0.015, 0.045, LIME)
    s = find(img, front_m=0.07)
    assert s is not None
    x, y, yaw = jersey.pose(s, 0.0, 0.0)
    assert math.hypot(x - 1.0, y - 0.75) < 0.01 and abs(math.degrees(yaw) - math.degrees(0.3)) < 3


def test_blue_face_screen_ahead_of_the_plate_is_not_the_plate():
    """Real frames (Nov 25): the robot's face screen is a ~45 cm^2 blue blob ~13 cm ahead of the
    ~140 cm^2 plate, so it sits at band distance on the other side: the bigger patch wins."""
    img = carpet()
    plate(img, (1.0, 0.75), 0.0)
    rect(img, (1.0, 0.75), 0.0, 0.165, 0.035, 0.03, BLUE)   # face: centre 7.5 cm beyond the band
    x, y, yaw = jersey.pose(find(img), 0.0, 0.0)
    assert math.hypot(x - 1.0, y - 0.75) < 0.01 and abs(math.degrees(yaw)) < 3

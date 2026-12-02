"""Goal edits (goals.py, App.goals_*, ops goals.*): the play frame puts the edited goals at -/+ length/2, y = 0, so brains,
keeper and referee use them; edits are idle + camera only; Save / Reset persist in field.json."""
import json
import math
import shutil
import time
from pathlib import Path

import pytest

from fc import goals as G
from fc import ops
from fc.app import App, ShotCounter, draw_field_jpeg
from fc.core import Ball, Pose, RobotObs, World, load_field
from fc.play import MatchFlow

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's config/field.json


def test_play_frame_puts_edited_goals_on_the_axis():
    assert G.PlayFrame.build(2.68, {}).identity
    e = {"west_dx": 0.05, "west_dy": -0.04, "east_dx": -0.02, "east_dy": 0.06}
    pf = G.PlayFrame.build(2.68, e)
    west, east = pf.to_play(-1.34 + 0.05, -0.04), pf.to_play(1.34 - 0.02, 0.06)
    assert west == pytest.approx((-pf.length / 2, 0.0), abs=1e-9)
    assert east == pytest.approx((pf.length / 2, 0.0), abs=1e-9)
    assert pf.length == pytest.approx(math.hypot(2.68 - 0.07, 0.10))
    for p in ((0.3, -0.7), (-1.2, 0.9)):
        assert pf.to_cam(*pf.to_play(*p)) == pytest.approx(p)


def test_world_into_play_frame_rotates_pose_and_ball_velocity():
    pf = G.PlayFrame.build(2.0, {"east_dy": 0.2})          # the east mouth 20 cm north: a small rotation
    w = World(1.0, Ball(1.0, 0.2, 1.0, 0.0, 0.9), {"blue": RobotObs("blue", Pose(1.0, 0.2, 0.0), 0.9, src="blob")})
    out = pf.world(w)
    assert (out.ball.x, out.ball.y) == pytest.approx(pf.to_play(1.0, 0.2))
    assert out.ball.vx == pytest.approx(math.cos(pf.th)) and out.ball.vy == pytest.approx(-math.sin(pf.th))
    o = out.robots["blue"]
    assert o.pose.yaw == pytest.approx(-pf.th) and o.src == "blob" and o.t == 0.9
    assert G.PlayFrame().world(w) is w


def test_nudge_clamps_and_drops_zero():
    e, clamped = G.nudge({}, "west", dx=0.01)
    assert e == {"west_dx": 0.01} and not clamped
    e, _ = G.nudge(e, "west", dx=-0.01)
    assert e == {}
    e, clamped = G.nudge({"east_dy": 0.29}, "east", dy=0.05)
    assert e == {"east_dy": G.LIM_M} and clamped
    e, _ = G.nudge({}, "east", dw=0.02, default_width=1.22)
    assert e == {"goal_width": 1.24}
    e, _ = G.nudge(e, "east", dw=-0.02, default_width=1.22)
    assert e == {}                                         # back at field.json's width: no override
    with pytest.raises(ValueError):
        G.nudge({}, "north", dx=0.01)
    assert G.describe({"west_dx": 0.03, "east_dy": -0.02, "goal_width": 1.3}) == \
        "west line +3 cm; east mouth -2 cm; width 1.30 m"


def test_save_load_reset_round_trip(tmp_path):
    p = tmp_path / "field.json"
    shutil.copy(TEST_FIELD, p)
    before = p.read_text()
    G.save_edit(p, {"west_dx": 0.03, "goal_width": 1.3, "junk": 1})
    assert G.load_edit(p) == {"west_dx": 0.03, "goal_width": 1.3}
    f = load_field(p)                                      # the Field loader ignores goal_edit
    assert f.goal_width == json.loads(before)["goal_width"]
    G.save_edit(p, {})
    assert p.read_text() == before                         # Reset leaves field.json as it was


def test_overlay_composition_maps_play_frame_to_the_same_pixel():
    h = [[0.3, 0.02, 0.5], [-0.01, 0.35, 0.45], [0.001, 0.002, 1.0]]   # some camera-frame homography
    pf = G.PlayFrame.build(2.68, {"west_dx": 0.04, "east_dy": -0.05})
    hc = G.compose(h, pf.affine())

    def apply(m, x, y):
        w = m[2][0] * x + m[2][1] * y + m[2][2]
        return ((m[0][0] * x + m[0][1] * y + m[0][2]) / w, (m[1][0] * x + m[1][1] * y + m[1][2]) / w)
    for p in ((0.0, 0.0), (pf.length / 2, 0.61), (-0.8, -0.5)):
        assert apply(hc, *p) == pytest.approx(apply(h, *pf.to_cam(*p)))


class FakeEye:
    paused = False

    def __init__(self, size=(2.68, 2.19)):
        self.size = size

    def calibrated_size(self):
        return self.size

    def note_cmds(self, now, cmds):
        pass

    def overlay(self):
        return {"floor": [[0.3, 0.0, 0.5], [0.0, 0.35, 0.5], [0.0, 0.0, 1.0]],
                "tag": [[0.3, 0.0, 0.5], [0.0, 0.35, 0.5], [0.0, 0.0, 1.0]], "aspect": 1.78}

    def status(self):
        return {"fps": 30.0, "calibrated": True, "message": "ok", "paused": False, "picture_age": 0.0}


@pytest.fixture
def cam_app(tmp_path):
    app = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    app.field_path = tmp_path / "field.json"               # never the real config
    shutil.copy(TEST_FIELD, app.field_path)
    app.eye = FakeEye()
    app._sync_field()
    yield app
    app.eye = None
    app.close()


def test_edit_moves_the_goals_every_holder_uses(cam_app):
    app = cam_app
    L0, brain = app.field.length, app.brains["blue"]
    assert brain.att_x == pytest.approx(L0 / 2)
    r = ops.call(app, "goals.nudge", {"goal": "east", "dx": -0.05})
    assert r["ok"] and r["edit"] == {"east_dx": -0.05} and not r["saved"]
    assert app.field.length == pytest.approx(L0 - 0.05)    # the shared Field: brains, Coach, referee, match flow
    assert brain.att_x == pytest.approx((L0 - 0.05) / 2) and app._goal_refs["blue"].f is app.field
    assert ops.call(app, "goals.nudge", {"goal": "west", "dw": 0.04})["ok"]
    assert app.field.goal_width == pytest.approx(app.goal_width_json + 0.04)
    s = app.state(lite=True)
    assert s["goals"]["edit"] == {"east_dx": -0.05, "goal_width": round(app.goal_width_json + 0.04, 4)}
    gm = s["goals"]["geom"]
    assert gm["goals"]["east"]["x"] == pytest.approx(app.field.length / 2, abs=1e-3)
    assert gm["fence"][1][0] == pytest.approx(L0 / 2 - app.pframe.ox, abs=1e-3)   # the fitted fence, in the play frame
    assert s["play"]["overlay"]["floor"] != app.eye.overlay()["floor"]             # composed with play -> camera
    # a fit change keeps the edit on top of the new size
    app.eye.size = (3.0, 2.2)
    app._sync_field()
    assert app.field.length == pytest.approx(3.0 - 0.05) and app.field.width == pytest.approx(2.2)


def test_referee_counts_a_goal_in_the_edited_mouth(cam_app):
    app = cam_app
    for _ in range(20):                                    # east mouth 20 cm north of the fitted centre
        assert ops.call(app, "goals.nudge", {"goal": "east", "dy": 0.01})["ok"]
    L, ref = app.fit_size[0], ShotCounter("red", app.field, app.params)
    y_cam = 0.2 + 0.61 + 0.05     # inside the edited mouth + margin, outside the fitted one (0.61 + 0.1)
    now = time.monotonic()
    seen = []
    for i, x in enumerate((L / 2 - 0.4, L / 2 - 0.2, L / 2 + 0.12, L / 2 + 0.15)):   # whole ball in, 2 fixes
        w = app.pframe.world(World(now, Ball(x, y_cam, 1.0, 0.0, now + 0.1 * i), {}))
        seen.append(ref.goal_seen(now + 0.1 * i, w))
    assert seen == [False, False, False, True]


def test_goal_edits_are_idle_and_camera_only(cam_app):
    app = cam_app
    app.mode = "match"
    r = ops.call(app, "goals.nudge", {"goal": "west", "dx": 0.01})
    assert r["code"] == "unavailable" and "idle" in r["error"] and app.goal_edit == {}
    assert ops.call(app, "goals.save")["code"] == "unavailable"
    app.mode = "idle"
    app.flow = MatchFlow([app.cfg["blue"], app.cfg["red"]], app.field, time.monotonic())   # a paused match counts too
    assert ops.call(app, "goals.nudge", {"goal": "west", "dx": 0.01})["code"] == "unavailable"
    app.flow = None
    assert app.goals_nudge("west", 0.01)["ok"]
    app.mode = "goalie"
    assert not app.goals_nudge("west", 0.01)["ok"] and app.goal_edit == {"west_dx": 0.01}
    app.mode, eye, app.eye = "idle", app.eye, None
    try:
        assert "camera only" in ops.call(app, "goals.nudge", {"goal": "west", "dx": 0.01})["error"]
    finally:
        app.eye = eye


def test_save_survives_restart_and_reset_removes_it(cam_app, tmp_path):
    app = cam_app
    before = app.field_path.read_text()
    app.goals_nudge("west", 0.02, -0.01)
    r = ops.call(app, "goals.save")
    assert r["ok"] and app.state(lite=True)["goals"]["saved"]
    assert G.load_edit(app.field_path) == {"west_dx": 0.02, "west_dy": -0.01}
    assert any("goals saved" in e["msg"] for e in app.events)
    r = ops.call(app, "goals.reset", {"confirm": True})
    assert r["ok"] and app.goal_edit == {} and app.pframe.identity
    assert app.field.length == pytest.approx(app.fit_size[0]) and app.field_path.read_text() == before


def test_camera_app_loads_the_saved_edit(monkeypatch, tmp_path):
    """A camera App starts with the saved edit applied; a sim App never applies one."""
    import fc.eye
    p = tmp_path / "field.json"
    shutil.copy(TEST_FIELD, p)
    G.save_edit(p, {"east_dx": 0.04})
    real = G.load_edit
    monkeypatch.setattr(G, "load_edit", lambda path: real(p))

    class Eye(FakeEye):
        def __init__(self, *a, **k):
            super().__init__()

        def start(self):
            return self
    monkeypatch.setattr(fc.eye, "Eye", Eye)
    app = App("camera", no_link=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        assert app.goal_edit == {"east_dx": 0.04} and app.goal_saved == app.goal_edit
        assert app.field.length == pytest.approx(app.fit_size[0] + 0.04) and not app.pframe.identity
    finally:
        app.eye = None
        app.close()
    app = App("sim", runs_root=tmp_path / "runs2", presets_dir=tmp_path / "presets")
    try:
        assert app.goal_edit == {} and app.pframe.identity
    finally:
        app.close()


def test_camera_fits_the_raw_field_json_rectangle_not_the_edited_goals(monkeypatch, tmp_path):
    """eye_fit_measured_field puts the corner tags on field.json's rectangle: a saved goal edit (play frame)
    must not change the size the Eye is given."""
    import fc.eye
    raw = load_field(TEST_FIELD)
    real = G.load_edit
    p = tmp_path / "field.json"
    shutil.copy(TEST_FIELD, p)
    G.save_edit(p, {"west_dx": -0.05, "east_dx": 0.04, "goal_width": 1.3})
    monkeypatch.setattr(G, "load_edit", lambda path: real(p))
    seen = []

    class Eye(FakeEye):
        def __init__(self, field, *a, **k):
            super().__init__()
            seen.append((field.length, field.width, field.goal_width))

        def start(self):
            return self
    monkeypatch.setattr(fc.eye, "Eye", Eye)
    app = App("camera", no_link=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    try:
        assert app.field.length == pytest.approx(raw.length + 0.09) and app.field.goal_width == 1.3   # play frame
        assert seen == [(raw.length, raw.width, raw.goal_width)]                                    # camera: raw
    finally:
        app.eye = None
        app.close()


def test_frame_overlay_draws_on_the_jpeg(cam_app):
    np = pytest.importorskip("numpy")
    cv2 = pytest.importorskip("cv2")
    ok, buf = cv2.imencode(".jpg", np.full((360, 640, 3), 90, np.uint8))
    jpg = buf.tobytes()
    app = cam_app
    app.goals_nudge("east", 0.03)
    with app.lock:
        out = draw_field_jpeg(jpg, app.overlay(), app.goals_state())
    img = cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR)
    assert img.shape == (360, 640, 3) and float(np.abs(img.astype(int) - 90).mean()) > 1.0
    assert draw_field_jpeg(jpg, None, app.goals_state()) is None

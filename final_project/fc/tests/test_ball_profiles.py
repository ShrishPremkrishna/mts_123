"""Ball profiles (purple / orange side by side): switching, persistence, live radius, colour pick, overlap warning."""
import json
import shutil
from pathlib import Path

import pytest

from fc import ballcal, ops
from fc.app import App
from fc.core import CONFIG

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's config/field.json

ORANGE = [{"lo": [8, 140, 140], "hi": [20, 255, 255]}]
RED_BOARD = {"red": [{"lo": [0, 120, 120], "hi": [10, 255, 255]}, {"lo": [172, 120, 120], "hi": [179, 255, 255]}],
             "blue": [{"lo": [101, 93, 171], "hi": [113, 255, 255]}]}


def make_app(tmp_path):
    for f in ("field.json", "ball_color.json"):
        if not (tmp_path / f).exists():
            shutil.copy((TEST_FIELD if f == "field.json" else CONFIG / f), tmp_path / f)
    a = App("sim", dry_run_ops=True, runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    a.field_path, a.ball_color_path = tmp_path / "field.json", tmp_path / "ball_color.json"
    a.ball_profiles_path = tmp_path / "ball_profiles.json"
    return a


@pytest.fixture
def app(tmp_path):
    a = make_app(tmp_path)
    yield a
    a.close()


class FakePerc:
    def __init__(self, cfg):
        self.cfg, self.ball_radius_px = cfg, 20.0


class FakeEye:
    """What the app's ball ops use of the Eye: cfg, perc, colours, robot colours and a ball calibration."""
    synthetic = False

    def __init__(self, radius, colors, robot_colors=None):
        self.cfg = {"ball": {"radius": radius, "colors": colors}}
        self.perc = FakePerc(self.cfg)
        self.robot_colors = dict(robot_colors or {})
        self.ball_color_source = "file"
        self.calls = []

    def close(self):
        pass

    def stop(self):
        pass

    def ball_colors(self):
        return [dict(c) for c in self.cfg["ball"]["colors"]]

    def set_ball_colors(self, colors):
        self.cfg["ball"]["colors"] = colors

    def frame(self):
        np = pytest.importorskip("numpy")
        return np.zeros((1080, 1920, 3), np.uint8), 1

    def ball_calibrate(self, u, v, k):
        self.calls.append((u, v))
        self.set_ball_colors(ORANGE)
        return {"colors": ORANGE, "how": "pixel", "u": u, "v": v, "candidates": 2}


def test_switch_profiles_live_and_saved(app, tmp_path):
    purple = ballcal.load(tmp_path / "ball_color.json")
    r0 = app.field.ball_radius
    with app.lock:
        assert app.ball_state()["profile"] == "purple" and app.ball_state()["radius"] == r0
    r = ops.call(app, "ball.use", {"profile": "orange"})
    assert r["ok"] and r["ball"]["profile"] == "orange"
    assert app.field.ball_radius == ballcal.ORANGE_RADIUS_GUESS
    assert app.brains["blue"].f.ball_radius == ballcal.ORANGE_RADIUS_GUESS          # brains share the live Field
    assert json.loads((tmp_path / "field.json").read_text())["ball_radius"] == ballcal.ORANGE_RADIUS_GUESS
    assert "goal_width" in json.loads((tmp_path / "field.json").read_text())        # other keys kept
    assert ballcal.load(tmp_path / "ball_color.json") == ballcal.ORANGE_GUESS
    saved = json.loads((tmp_path / "ball_profiles.json").read_text())
    assert saved["active"] == "orange" and saved["profiles"]["purple"]["colors"] == purple
    r = ops.call(app, "ball.use", {"profile": "purple"})
    assert r["ok"] and app.field.ball_radius == r0 and ballcal.load(tmp_path / "ball_color.json") == purple
    assert ops.call(app, "ball.use", {"profile": "green"})["code"] == "bad_args"


def test_profile_and_radius_persist_over_restart(tmp_path):
    a = make_app(tmp_path)
    try:
        assert ops.call(a, "ball.use", {"profile": "orange"})["ok"]
        assert ops.call(a, "ball.radius", {"cm": 10.6})["ok"]
    finally:
        a.close()
    b = make_app(tmp_path)   # a restart: field.json carries the active radius, the profiles file the rest
    try:
        b.field.ball_radius = json.loads((tmp_path / "field.json").read_text())["ball_radius"]   # (App reads CONFIG)
        with b.lock:
            st = b.ball_state()
        assert st["profile"] == "orange" and st["radius"] == pytest.approx(0.106)
        assert b._balls()["profiles"]["orange"]["radius"] == pytest.approx(0.106)
        assert ops.call(b, "ball.use", {"profile": "purple"})["ok"] and b.field.ball_radius == pytest.approx(0.089)
    finally:
        b.close()


def test_radius_updates_eye_live_and_is_idle_only(app):
    eye = app.eye = FakeEye(0.089, [{"lo": [151, 151, 191], "hi": [163, 255, 255]}])
    r = ops.call(app, "ball.radius", {"cm": 11.0})
    assert r["ok"] and app.field.ball_radius == pytest.approx(0.11)
    assert eye.cfg["ball"]["radius"] == pytest.approx(0.11)                           # ball height in the eye
    assert eye.perc.ball_radius_px == pytest.approx(20.0 * 0.11 / 0.089)               # expected size in pixels
    assert ops.call(app, "ball.radius", {"cm": 50})["code"] == "bad_args"
    app.mode = "goalie"
    for name, args in (("ball.radius", {"cm": 9.0}), ("ball.use", {"profile": "orange"}), ("ball.pick", {"u": .5, "v": .5})):
        r = ops.call(app, name, args)
        assert r["code"] == "unavailable" and "idle" in r["error"], name
    app.mode = "idle"
    assert app.field.ball_radius == pytest.approx(0.11)


def test_switch_applies_colour_to_the_eye(app):
    eye = app.eye = FakeEye(0.089, [{"lo": [151, 151, 191], "hi": [163, 255, 255]}])
    assert ops.call(app, "ball.use", {"profile": "orange"})["ok"]
    assert eye.ball_colors() == ballcal.ORANGE_GUESS and eye.ball_color_source == "ball profile orange"
    assert eye.cfg["ball"]["radius"] == ballcal.ORANGE_RADIUS_GUESS


def test_pick_saves_into_the_active_profile_and_warns(app, tmp_path):
    assert ops.call(app, "ball.pick", {"u": .5, "v": .5})["code"] == "unavailable"     # sim: no camera
    eye = app.eye = FakeEye(0.089, [{"lo": [151, 151, 191], "hi": [163, 255, 255]}], RED_BOARD)
    assert ops.call(app, "ball.use", {"profile": "orange"})["ok"]
    r = ops.call(app, "ball.pick", {"u": .25, "v": .5})
    assert r["ok"] and r["profile"] == "orange" and eye.calls == [(480.0, 540.0)]
    assert any("red robot" in w for w in r["warnings"]) and any("2 ball-coloured" in w for w in r["warnings"])
    saved = json.loads((tmp_path / "ball_profiles.json").read_text())
    assert saved["profiles"]["orange"]["colors"] == ORANGE and saved["profiles"]["purple"]["colors"] != ORANGE
    assert ballcal.load(tmp_path / "ball_color.json") == ORANGE
    with app.lock:
        st = app.ball_state()
    assert st["profile"] == "orange" and len(st["warnings"]) == 1 and "red robot" in st["warnings"][0]


def test_overlap_warning():
    assert ballcal.overlap_warnings(ORANGE, RED_BOARD) == [w for w in ballcal.overlap_warnings(ORANGE, RED_BOARD)
                                                           if "red robot" in w and "H 8-10" in w]
    assert len(ballcal.overlap_warnings(ORANGE, RED_BOARD)) == 1
    purple = [{"lo": [151, 151, 191], "hi": [163, 255, 255]}]
    assert ballcal.overlap_warnings(purple, RED_BOARD) == []
    assert ballcal.overlap_warnings(ORANGE, {"red": []}) == []                        # uncalibrated board: no claim
    dark = [{"lo": [8, 140, 140], "hi": [20, 255, 255]}]
    assert ballcal.overlap_warnings(dark, {"red": [{"lo": [0, 120, 0], "hi": [10, 255, 120]}]}) == []   # V apart


def test_missing_or_bad_profiles_file_starts_from_the_ball_in_use(tmp_path):
    cols = [{"lo": [1, 2, 3], "hi": [4, 5, 6]}]
    d = ballcal.load_profiles(tmp_path / "none.json", cols, 0.089)
    assert d["active"] == "purple" and d["profiles"]["purple"] == {**d["profiles"]["purple"], "colors": cols, "radius": 0.089}
    assert d["profiles"]["orange"]["colors"] == ballcal.ORANGE_GUESS
    (tmp_path / "bad.json").write_text('{"active": "orange", "profiles": {"orange": {"radius": 5, "colors": "x"}}}')
    d = ballcal.load_profiles(tmp_path / "bad.json", cols, 0.089)
    assert d["active"] == "orange" and d["profiles"]["orange"]["radius"] == ballcal.ORANGE_RADIUS_GUESS
    assert d["profiles"]["orange"]["colors"] == []
    shipped = ballcal.load_profiles(CONFIG / "ball_profiles.json", None, 0.089)
    assert set(shipped["profiles"]) == set(ballcal.PROFILES) and shipped["profiles"]["purple"]["colors"]


def test_state_carries_the_ball(app):
    s = app.state(lite=True)
    assert s["ball"]["profile"] in ballcal.PROFILES and s["ball"]["radius"] == app.field.ball_radius
    assert s["avail"]["ball.use"]["enabled"] and not s["avail"]["ball.pick"]["enabled"]

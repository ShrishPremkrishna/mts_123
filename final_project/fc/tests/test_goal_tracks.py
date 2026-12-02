"""Camera referee (ShotCounter.goal_seen): real Dec 1 match tracks and the cases around them.

Video truth (overhead.mp4, checked frame by frame with the saved camera calibration projected on top):
- 20261202T010443Z: no goal. At 105 s the ball rolls to the west bottom post and stops in front of the mouth;
  the old rule counted it (camera: centre 1.4 cm over the fitted line).
- 20261202T014050Z: at ~43 s red pushes the ball at walking speed into the bottom corner of the west goal, where it
  lies in the net (camera: 0.19 m behind the line) until a person takes it out at ~67 s; the old rule missed it (the
  ball was 0.149 m out 1.5 s before the crossing, the rule wanted 0.15 m). At ~147 s blue pushes the ball the same
  way into the bottom corner of the east goal (camera: 0.15 m behind the line), where it stays until full time.
  The ball resting against the east post from the field side (77-137 s, camera: centre 0-4 cm in front) is no goal.
"""
import gzip
import json
from pathlib import Path

import pytest

from fc.app import ShotCounter
from fc.core import Ball, Field, World, load_field

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # test geometry, never the site's config/field.json

TRACKS = Path(__file__).parent / "data" / "goal_tracks_dec1.json.gz"


def replay(run: dict) -> list[tuple[float, str]]:
    """The match referee (App._goal_events) over a logged track: [(seconds into the match, scoring team)]."""
    f = Field(**run["field"])
    refs = {t: ShotCounter(t, f, {}) for t in ("blue", "red")}
    out = []
    for now, x, y, age in run["fixes"]:
        w = World(now, Ball(x, y, 0.0, 0.0, now - age), {})
        out += [(now, "red" if d == "blue" else "blue") for d, sc in refs.items() if sc.goal_seen(now, w)]
    return out


@pytest.fixture(scope="module")
def runs():
    return json.loads(gzip.decompress(TRACKS.read_bytes()))["runs"]


def test_dec1_matches_count_the_goals_the_video_shows(runs):
    assert replay(runs["20261202T010443Z-match"]) == []
    goals = replay(runs["20261202T014050Z-match"])
    assert [team for _, team in goals] == ["red", "blue"]
    assert 43.0 < goals[0][0] < 44.5 and 146.0 < goals[1][0] < 148.0


def feed(sc: ShotCounter, fixes, t0: float = 0.0, dt: float = 1 / 15) -> list[float]:
    """Fixes (x, y) or None (unseen) at 15 Hz; times at which a goal fired."""
    out = []
    for k, fx in enumerate(fixes):
        t = t0 + k * dt
        w = World(t, Ball(fx[0], fx[1], 0.0, 0.0, t) if fx else None, {})
        if sc.goal_seen(t, w):
            out.append(round(t, 3))
    return out


def roll(x0: float, x1: float, y: float, v: float, hz: float = 15.0) -> list[tuple[float, float]]:
    n = max(1, round(abs(x1 - x0) / v * hz))
    return [(x0 + (x1 - x0) * k / n, y) for k in range(n + 1)]


def test_slow_push_counts_once_and_rearms_when_the_ball_is_back_in_play():
    f = load_field(TEST_FIELD)
    L = f.length / 2
    sc = ShotCounter("blue", f, {})
    push = roll(-L + 0.10, -L - 0.20, -0.45, 0.10)           # 10 cm/s from 10 cm out: never 0.15 m out
    lie = [(-L - 0.20, -0.45)] * 300                          # 20 s in the net
    assert len(feed(sc, push + lie)) == 1
    assert feed(sc, [(-L + 0.2, 0.0)] * 5 + [(-L - 0.2, 0.0)] * 5, t0=40) == []   # not back in play: no second goal
    assert len(feed(sc, [(-L + 0.5, 0.0)] + roll(-L + 0.5, -L - 0.2, 0.0, 1.0), t0=60)) == 1


def test_tracking_gap_at_the_net():
    f = load_field(TEST_FIELD)
    L, gw = f.length / 2, f.goal_width / 2
    hidden = [None] * 45                                      # 3 s: robot / net hide the ball
    sc = ShotCounter("red", f, {})                            # last seen at the mouth, found in the net: goal
    assert len(feed(sc, roll(L - 0.6, L - 0.1, 0.2, 0.3) + hidden + [(L + 0.2, 0.25)] * 10)) == 1
    sc = ShotCounter("red", f, {})                            # last seen 1 m out: carried / placed, no goal
    assert feed(sc, [(L - 1.0, 0.2)] * 5 + hidden + [(L + 0.2, 0.25)] * 10) == []
    sc = ShotCounter("red", f, {})                            # gone > GAP_S
    assert feed(sc, [(L - 0.1, 0.2)] * 5 + [None] * 90 + [(L + 0.2, 0.25)] * 10) == []
    sc = ShotCounter("red", f, {})                            # first seen in the goal (ball left there)
    assert feed(sc, [(L + 0.2, 0.0)] * 30) == []
    sc = ShotCounter("red", f, {})                            # last seen beside the post, gap, then behind the line
    assert feed(sc, [(L - 0.1, gw + 0.25)] * 5 + hidden + [(L + 0.2, gw - 0.1)] * 10) == []


def test_not_goals_on_the_line_wide_or_far_behind():
    f = load_field(TEST_FIELD)
    L, gw = f.length / 2, f.goal_width / 2
    sc = ShotCounter("blue", f, {})                           # resting on the line, a few cm over in jitter
    jitter = [(-L + 0.01 * ((k % 7) - 3), 0.3) for k in range(300)]
    assert feed(sc, roll(-L + 0.8, -L, 0.3, 0.5) + jitter) == []
    sc = ShotCounter("blue", f, {})                           # behind the line wide of the mouth (+ MOUTH_M)
    assert feed(sc, roll(-L + 0.5, -L - 0.25, -(gw + 0.2), 0.5) + [(-L - 0.25, -0.3)] * 30) == []
    sc = ShotCounter("blue", f, {})                           # one stray fix in the goal
    assert feed(sc, [(-L + 0.3, 0.0), (-L - 0.2, 0.0), (-L + 0.3, 0.0)] * 5) == []
    sc = ShotCounter("blue", f, {})                           # far behind the net (a person carrying something pink)
    assert feed(sc, [(-L + 0.3, 0.0)] * 3 + [(-L - 1.2, 0.0)] * 10) == []

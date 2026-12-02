"""Run summary metrics (runlog.Metrics): vx reversals per moving minute, the share the robot never followed,
tilt share and max. Synthetic 30 Hz ticks, no app."""
import math

import pytest

from fc.core import Pose, RobotObs, World
from fc.runlog import Metrics

HZ = 30


def run(vx_of, x_of=lambda t: 0.0, tilt_of=lambda t: None, seconds=6.0, yaw=0.0, ack_age=0.03):
    """Tick a one-robot Metrics: commanded vx_of(t), camera x_of(t) along heading `yaw`, ack tilt_of(t)."""
    m = Metrics(["blue"], 0.0)
    for i in range(int(seconds * HZ)):
        t = i / HZ
        x = x_of(t)
        w = World(t, None, {"blue": RobotObs("blue", Pose(x * math.cos(yaw), x * math.sin(yaw), yaw), t)})
        tilt = tilt_of(t)
        link = {"blue": {"imu": {"level": "ok", "tilt_deg": tilt}, "ack_age": ack_age}} if tilt is not None else {}
        m.tick(t, w, {"blue": (vx_of(t), 0.0, 0.0, "x")}, 1.0, link)
    return m.summary(seconds)["robots"]["blue"]


def test_jitter_the_robot_never_follows_is_counted_and_useless():
    """+-0.3 m/s flipping every 0.2 s (faster than the ~0.3 s loop): 5 reversals/s, the robot stands still."""
    s = run(lambda t: 0.3 if int(t / 0.2) % 2 == 0 else -0.3)
    assert s["moving_s"] == pytest.approx(6.0, abs=0.1)
    assert s["vx_reversals"] == 29 and s["vx_rev_per_min"] == pytest.approx(29 * 60 / 6.0, rel=0.02)
    assert s["vx_rev_useless"] == 1.0


def test_reversals_the_robot_follows_are_not_useless():
    """Forward 1.5 s, back 1.5 s, at 0.3 m/s; the camera sees the robot do it (0.2 s late)."""
    vx = lambda t: 0.3 if int(t / 1.5) % 2 == 0 else -0.3                     # noqa: E731

    def x(t):   # integral of vx delayed 0.2 s
        t = max(0.0, t - 0.2)
        k, r = int(t / 1.5), t % 1.5
        return 0.3 * (r if k % 2 == 0 else 1.5 - r)
    s = run(vx, x)
    assert s["vx_reversals"] == 3 and s["vx_rev_useless"] == 0.0


def test_stop_then_go_and_small_commands_are_not_reversals():
    s = run(lambda t: 0.3 if t < 2 else (0.0 if t < 3 else -0.3))             # 1 s stop between: deliberate
    assert s["vx_reversals"] == 0 and s["vx_rev_useless"] is None
    s = run(lambda t: 0.04 if int(t / 0.2) % 2 == 0 else -0.04)               # below VX_MIN: noise, not motion
    assert s["vx_reversals"] == 0 and s["moving_s"] == 0.0 and s["vx_rev_per_min"] is None


def test_forward_speed_uses_the_heading():
    """Same jitter, robot facing +y and walking forward the whole time: the -vx flips are useless,
    the +vx ones (already followed) are not."""
    s = run(lambda t: 0.3 if int(t / 0.2) % 2 == 0 else -0.3, x_of=lambda t: 0.2 * t, yaw=math.pi / 2)
    assert s["vx_rev_useless"] == pytest.approx(0.5, abs=0.05)


def test_tilt_share_of_moving_time_and_max():
    tilt = lambda t: 25.0 if 1.0 <= t < 2.5 else 5.0                         # noqa: E731
    s = run(lambda t: 0.0 if t >= 5 else 0.3, tilt_of=tilt)
    assert s["tilt20_frac"] == pytest.approx(1.5 / 5.0, abs=0.02) and s["tilt_max_deg"] == 25.0
    s = run(lambda t: 0.3, tilt_of=lambda t: 40.0, ack_age=2.0)              # stale ack: not a reading
    assert s["tilt20_frac"] is None and s["tilt_max_deg"] is None
    assert run(lambda t: 0.3)["tilt20_frac"] is None                          # sim: no IMU in the link

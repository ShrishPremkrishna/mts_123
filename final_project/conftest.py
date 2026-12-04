"""`--fast`: the pre-push test set. Without it every test runs, as before.

    ../.venv-fc/bin/python -m pytest -q --fast fc/tests fc/robot/tests      # ~1.5 min on an idle Mac
    ../.venv-fc/bin/python -m pytest -q fc/tests fc/robot/tests overhead_perception/tests   # everything

`--fast` leaves out the tests listed here (measured Dec 3: 240 of 1108 tests, 85 % of the CPU time): the camera
library's own tests, the Pi setup scripts' tests and the slow end-to-end cases. Every E-STOP, latch, bridge,
signed-link and re-arm test stays in. Run everything before a robot restage, and a script's own test file when that
script changes (fc/robot/net.sh -> test_fc_net.py, fc/robot/provision/ -> test_provision.py, ...).
A new slow test goes in one of these two lists.
"""
from pathlib import Path

import pytest

# whole files / folders, relative to final_project
SLOW_PATHS = (
    "overhead_perception/tests/",            # the camera library's own tests (code unchanged since Nov 28)
    "fc/robot/tests/test_fc_net.py",         # Pi setup scripts: bash with fake tools, started per call
    "fc/robot/tests/test_provision.py",
    "fc/robot/tests/test_clone_live.py",
    "fc/robot/tests/test_i2c_recover.py",
    "fc/robot/tests/test_visitor.py",
)
# single tests: real-time sims, a real camera child process, fixed timeouts
SLOW_TESTS = (
    "fc/tests/test_ctl.py::test_rollcal_live_against_sim_app",
    "fc/tests/test_eye_capture.py::test_respawns_on_stall_freeze_and_hang_and_frees_the_child",
    "fc/tests/test_eye_capture.py::test_reconnect_keeps_the_pinned_size_and_device",
    "fc/tests/test_eye_capture.py::test_added_latency_and_cpu_per_frame",
    "fc/tests/test_eye_capture.py::test_a_start_with_frozen_warmup_frames_is_not_killed_early",
    "fc/tests/test_eye_capture.py::test_waits_for_a_camera_that_is_not_there_yet",
    "fc/tests/test_eye_capture.py::test_eye_keeps_its_calibration_across_a_reconnect",
    "fc/tests/test_eye_capture.py::test_eye_fits_again_when_the_camera_reports_the_other_lens",
    "fc/tests/test_eye.py::test_tracks_robot_and_never_stalls_for_an_absent_one",
    "fc/tests/test_eye.py::test_fused_heading_does_not_step_when_the_source_flaps",
    "fc/tests/test_app.py::test_goto_reports_error",
    "fc/tests/test_app.py::test_show_match_celebrates_then_walks_to_the_spots",
    "fc/tests/test_app.py::test_step_pipeline_in_sim",
    "fc/tests/test_play.py::test_recording_survives_the_app_dying_mid_run",
    "fc/tests/test_fcnet.py::test_forget_runs_detached_on_every_robot",
)


def pytest_addoption(parser):
    parser.addoption("--fast", action="store_true", default=False,
                     help="skip the slow tests (SLOW_PATHS / SLOW_TESTS in final_project/conftest.py)")


HERE = Path(__file__).resolve().parent


def _rel(path) -> str:
    try:
        return Path(path).resolve().relative_to(HERE).as_posix()
    except ValueError:
        return ""


def pytest_ignore_collect(collection_path, config):
    """--fast does not even import the slow files and folders."""
    if config.getoption("--fast"):
        rel = _rel(collection_path)
        if rel and (rel + "/" if collection_path.is_dir() else rel).startswith(SLOW_PATHS):
            return True
    return None


def pytest_collection_modifyitems(config, items):
    keep, drop = [], []
    for it in items:
        rel = _rel(it.path)
        slow = rel.startswith(SLOW_PATHS) or f"{rel}::{getattr(it, 'originalname', None) or it.name}" in SLOW_TESTS
        if slow:
            it.add_marker(pytest.mark.slow)
        (drop if slow and config.getoption("--fast") else keep).append(it)
    if drop:
        config.hook.pytest_deselected(items=drop)
        items[:] = keep

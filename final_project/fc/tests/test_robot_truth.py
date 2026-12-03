"""The app's robot state follows fcctl status (Nov 30): a rebooted robot with its stack off offers Home, a robot whose
legs went off while it should be standing counts as down (Get up), and stale evidence never clears a latch."""
import json
import time

import pytest

import fc.app as fcapp
from fc.app import App
from fc.play import PHASE_FRESH_S


def wait(pred, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


@pytest.fixture
def app(tmp_path, monkeypatch):
    """Real (not dry-run) robot ops; every ssh answers with the status in `reply`."""
    reply = {"st": {"phase": "off", "estopped": False}, "rc": 0, "calls": []}

    def fake_run(cmd, **kw):
        reply["calls"].append(cmd)
        return fcapp.subprocess.CompletedProcess(cmd, reply["rc"], json.dumps(reply["st"]) + "\n", "")

    monkeypatch.setattr(fcapp.subprocess, "run", fake_run)
    a = App("sim", runs_root=tmp_path / "runs", presets_dir=tmp_path / "presets")
    a.reply = reply
    yield a
    a.close()


def status(app, rid, st, t0=None):
    """One robot.status op answered with st (synchronously)."""
    app.reply["st"] = st
    state = {"op": "status", "cmd": "", "running": True, "rc": None, "out": "", "t": "", "timeout_s": 60,
             "t0": time.monotonic() if t0 is None else t0, "seq": 99}
    app.ops[rid] = state
    app._run_op(rid, state, ["ssh"], 60)
    assert not state["running"]


def old_phase(app, rid, phase, age=200.0):
    app._set_phase(rid, phase)
    app.robot_phase_t[rid] = time.monotonic() - age


def setup(app, rid):
    """The robot card's step as a real robot's card shows it (the sim app's cards say "Simulated")."""
    src, app.source = app.source, "camera"
    try:
        with app.lock:
            return app.play_state(time.monotonic())["robots"][rid]["setup"]
    finally:
        app.source = src


def test_rebooted_robot_with_its_stack_off_clears_the_robot_latch_and_offers_home(app):
    old_phase(app, "blue", "ready")                         # standing and linked, 200 s ago
    app._latch("blue", "robot", confirmed=True, reason="fallen")
    su = setup(app, "blue")
    assert su["state"] == "DOWN" and su["primary"]["op"] == "robot.getup"   # old phase: Get up (never homes)
    # battery swap + reboot: fcctl status says stack off; the Pi's latch file survives the reboot
    status(app, "blue", {"phase": "off", "estopped": True, "estop": {"reason": "fallen"}})
    assert "blue" not in app.estops and app.halted("blue") is None
    su = setup(app, "blue")
    assert su["state"] == "OFF" and su["primary"]["label"] == "Home" and su["primary"]["args"] == {"home": True}


def test_status_older_than_the_latch_never_clears_it(app):
    old_phase(app, "blue", "ready")
    t_asked = time.monotonic()
    time.sleep(0.01)
    app._latch("blue", "robot", confirmed=True, reason="fallen")      # latched while that status was in flight
    status(app, "blue", {"phase": "off", "estopped": False}, t0=t_asked)
    assert app.estops["blue"]["reason"] == "fallen"


def test_failed_status_changes_nothing(app):
    old_phase(app, "blue", "ready")
    app._latch("blue", "robot", confirmed=True, reason="fallen")
    app.reply["rc"] = 255
    status(app, "blue", {"phase": "off", "estopped": False})
    assert "blue" in app.estops and app.robot_phase["blue"] == "ready"


def test_failed_background_status_makes_the_phase_unknown_not_a_stale_ready(app):
    """A status that gets no answer (ssh down) was dropped: the card kept an old "ready" and offered Ready on a robot
    nobody could reach. Now the phase is unknown and the card says Check."""
    app._set_phase("blue", "ready")
    app.reply["rc"] = 255
    app._refresh_status("blue")
    assert "blue" not in app.robot_phase
    su = setup(app, "blue")
    assert su["state"] == "UNKNOWN" and su["primary"]["op"] == "robot.status"
    # ... but a READY robot whose bridge still acks stays ready: the acks are live evidence, the lost ssh is not
    # (eduroam: one failed status right after a good Ready refused Start until Check)
    app._set_phase("blue", "ready")
    link, lstat = app.link, app._lstat
    app.link, app._lstat = object(), {"blue": {"connected": True}}
    try:
        app._refresh_status("blue")
        assert app.robot_phase["blue"] == "ready"
        app._lstat = {"blue": {"connected": False}}
        app._refresh_status("blue")
        assert "blue" not in app.robot_phase
    finally:
        app.link, app._lstat = link, lstat


def test_operator_estop_needs_an_explicit_action_but_home_stays_reachable(app):
    old_phase(app, "blue", "ready")
    app.estop("blue")
    status(app, "blue", {"phase": "off", "estopped": True})
    assert app.estops["blue"]["by"] == "operator"           # a press is never cleared by a status
    su = setup(app, "blue")
    assert su["state"] == "OFF" and su["primary"]["label"] == "Home"   # ... but the stack is off: Home on the stand


def test_robot_latch_kept_while_its_acks_say_latched_or_it_is_limp(app):
    old_phase(app, "blue", "ready")
    app._latch("blue", "robot", confirmed=True, reason="fallen")
    app._lstat = {"blue": {"connected": True, "estopped": True}}
    status(app, "blue", {"phase": "off", "estopped": True})
    assert "blue" in app.estops                              # the bridge still acks estopped
    app._lstat = {}
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert "blue" in app.estops                              # lying limp: still down
    status(app, "blue", {"phase": "ready", "estopped": False})
    assert "blue" not in app.estops                          # standing, not latched (re-armed on the Pi)


def test_legs_off_while_expected_standing_counts_as_down(app):
    app._set_phase("blue", "ready")                          # Ready ended: the app expects it standing
    time.sleep(0.01)
    # walker's own tilt cutoff: legs off, no e-stop anywhere (bridge unlatched)
    status(app, "blue", {"phase": "homed", "estopped": False})
    e = app.estops["blue"]
    assert e["by"] == "robot" and e["reason"] == "legs off" and app.halted("blue") == "estopped"
    su = setup(app, "blue")
    assert su["state"] == "DOWN" and su["primary"]["op"] == "robot.getup" and "BELLY OR FEET" in su["say"]


def test_lying_down_on_purpose_is_not_a_fall(app):
    app._set_phase("blue", "homed")                          # Lie down (stay homed) ended: homed expected
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert "blue" not in app.estops
    app._set_phase("blue", None)                             # unknown (stack stop): no expectation either
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert "blue" not in app.estops


def test_status_during_another_op_never_latches(app):
    app._set_phase("blue", "ready")
    app.ops["blue"] = {"op": "getup", "running": True}       # a Get up started after the status was asked
    app.reply["st"] = {"phase": "homed", "estopped": False}
    app._refresh_status("blue")
    assert "blue" not in app.estops


def test_home_rearms_like_fcctl(app, monkeypatch):
    """fcctl ready --confirm (Home) clears the Pi's latch before homing: the app's latch from before ends too."""
    class FakeProc:
        def __init__(self, cmd, **kw):
            self.stdout = iter(['{"phase":"starting","ok":true}\n',
                                '{"phase":"homed","ok":true,"elapsed":30,"done":true,"next":"ready"}\n'])

        def wait(self):
            return 0

    monkeypatch.setattr(fcapp.subprocess, "Popen", FakeProc)
    app.estop("blue")
    app._set_phase("blue", "off")
    assert app.robot_op({"robot": "blue", "op": "ready", "confirm": True, "home": True})["ok"]
    assert wait(lambda: not app.ops["blue"]["running"], 2)
    assert "blue" not in app.estops and app.robot_phase["blue"] == "homed"
    assert setup(app, "blue")["state"] == "HOMED"            # next: Ready on the floor, not Get up


def test_status_watch_rechecks_a_stale_down_robot_and_a_tipped_one(app, monkeypatch):
    seen = []
    monkeypatch.setattr(app, "_refresh_status", lambda rid: seen.append(rid))
    app.source = "camera"                                    # the watch is for real robots only
    try:
        now = time.monotonic()
        app._set_phase("blue", "ready")
        app._set_phase("red", "ready")
        app._status_watch(now)
        assert seen == []                                    # fresh and healthy: nothing to ask
        app._latch("blue", "robot", confirmed=True, reason="fallen")
        app._status_watch(now)
        assert seen == []                                    # fresh phase: still nothing
        app.robot_phase_t["blue"] = now - PHASE_FRESH_S - 1
        app._status_watch(now)
        assert wait(lambda: seen == ["blue"], 1)
        app._status_watch(now + 1)
        assert seen == ["blue"]                              # rate limited
        app.robot_phase_t["red"] = now - 1                   # red: fresh "ready" from before it tipped
        app._fall_suspect["red"] = now                       # red tipped over: legs off?
        app._status_watch(now + 0.5)
        assert seen == ["blue"]                              # settles first
        app._status_watch(now + 1.5)
        assert wait(lambda: seen == ["blue", "red"], 1)
        app.ops["red"] = {"op": "getup", "running": True}
        app._watch_t.clear()
        app._fall_suspect["red"] = now + 2
        app._status_watch(now + 5)
        assert wait(lambda: seen.count("blue") == 2, 1) and seen.count("red") == 1   # never while red's op runs
        app.dry_run_ops = True
        app._watch_t.clear()
        app._status_watch(now + 100)
        time.sleep(0.05)
        assert len(seen) == 3                                # pretend robots: no ssh
    finally:
        app.source = "sim"


# ---- review of cba8d70 (Nov 30) ----------------------------------------------------------------------------------
def test_operator_press_on_top_of_a_robot_latch_is_not_cleared_by_robot_evidence(app):
    """Esc after the fallen cutoff latched: the press is a fresh operator latch, which no status clears."""
    old_phase(app, "blue", "ready")
    app._latch("blue", "robot", confirmed=True, reason="fallen")
    time.sleep(0.01)
    app.estop("blue")
    e = app.estops["blue"]
    assert e["by"] == "operator" and "fallen" in e["reason"]
    status(app, "blue", {"phase": "off", "estopped": True})
    assert "blue" in app.estops


def test_operator_press_on_legs_off_latch_survives_a_status_asked_before_it(app):
    app._set_phase("blue", "ready")
    time.sleep(0.01)
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert app.estops["blue"]["reason"] == "legs off"
    time.sleep(0.01)
    t_asked = time.monotonic()
    time.sleep(0.01)
    app.estop("blue")
    status(app, "blue", {"phase": "ready", "estopped": False}, t0=t_asked)
    assert app.estops["blue"]["by"] == "operator"


def test_late_status_after_lie_down_does_not_fake_legs_off(app):
    app._set_phase("blue", "ready")
    time.sleep(0.01)
    t_asked = time.monotonic()
    time.sleep(0.01)
    app._set_phase("blue", "homed")                   # Lie down (stay homed) finished ok
    status(app, "blue", {"phase": "ready", "estopped": False, "temp_c": 51.0}, t0=t_asked)   # older answer lands late
    assert app.robot_phase["blue"] == "homed" and app.robot_status["blue"]["temp_c"] == 51.0
    time.sleep(0.01)
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert "blue" not in app.estops


def test_legs_off_latch_needs_get_up_while_a_match_runs(app):
    """Standing unlatched again (R3 toggled) mid-match must not put it back into play by itself; idle it clears."""
    app._set_phase("blue", "ready")
    time.sleep(0.01)
    status(app, "blue", {"phase": "homed", "estopped": False})
    assert app.estops["blue"]["reason"] == "legs off"
    app.mode = "match"
    time.sleep(0.01)
    status(app, "blue", {"phase": "ready", "estopped": False})
    assert "blue" in app.estops
    app.mode = "idle"
    time.sleep(0.01)
    status(app, "blue", {"phase": "ready", "estopped": False})
    assert "blue" not in app.estops


def test_status_asked_before_a_reset_to_unknown_never_lands(app):
    """Stop stack resets the phase to unknown; a status asked before that and landing later is stale: no fresh "ready"."""
    app._set_phase("blue", "ready")
    time.sleep(0.01)
    t_asked = time.monotonic()
    time.sleep(0.01)
    app._set_phase("blue", None)                    # Stop stack finished: unknown until the next status
    status(app, "blue", {"phase": "ready", "estopped": False}, t0=t_asked)
    assert app.robot_phase.get("blue") is None and app.phase_age("blue") is None
    status(app, "blue", {"phase": "off", "estopped": False})       # a status asked after the reset still lands
    assert app.robot_phase.get("blue") == "off"


def test_ssh_falls_back_to_lan_when_the_configured_host_is_silent(app):
    """Tailscale down at a venue router: ops go to the robot's mDNS name, then its venue address; a live host wins."""
    from fc.app import pick_ssh_host
    up = set()
    app.ssh_probe = lambda h: h in up
    app.udp_hosts["blue"] = "192.168.8.20"
    cmd = ["ssh", "-o", "BatchMode=yes", "--", "mts", "bash ~/fc-v1/robot/fcctl.sh status"]
    up.add("pi@mts.local")
    state = {"cmd": " ".join(cmd)}
    assert app._ssh_via("blue", cmd, state)[4] == "pi@mts.local" and "pi@mts.local" in state["cmd"]
    up.clear(); up.add("pi@192.168.8.20")
    assert app._ssh_via("blue", cmd)[4] == "pi@192.168.8.20"
    up.add("mts")
    assert app._ssh_via("blue", cmd) == cmd                                  # configured host answers: unchanged
    up.clear()
    assert app._ssh_via("blue", cmd) == cmd                                  # nobody answers: ssh reports why
    assert app._ssh_via("blue", ["echo", "DRY-RUN:", *cmd])[0] == "echo"     # dry run untouched
    t0 = time.monotonic()                                                    # a hanging probe costs at most wait_s
    assert pick_ssh_host(["a", "b"], probe=lambda h: h == "b" or time.sleep(5), wait_s=0.3) == "b"
    assert time.monotonic() - t0 < 1.0
    app.reply["st"] = {"phase": "homed", "estopped": False}                  # a real op goes via the fallback
    app.ssh_probe = lambda h: h == "pi@mts.local"
    app._refresh_status("blue")
    assert app.reply["calls"][-1][-2] == "pi@mts.local"


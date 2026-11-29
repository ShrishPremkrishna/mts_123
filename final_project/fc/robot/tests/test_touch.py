"""touch.sh against a fake sysfs (no hardware): the GT911 is unbound by off and bound back by on."""
import json
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "..", "touch.sh")



def fake_sys(tmp_path, addr="005d", driver="Goodix-TS"):
    """A driver dir whose unbind/bind files are handled by the fake sudo (it moves the device's driver link)."""
    sysd = tmp_path / "sys"
    drv = sysd / "bus" / "i2c" / "drivers" / driver
    dev = sysd / "bus" / "i2c" / "devices" / f"1-{addr}"
    drv.mkdir(parents=True)
    dev.mkdir(parents=True)
    (dev / "driver").symlink_to(drv)
    return sysd, drv, dev


def run(tmp_path, sysd, *args):
    sudo = tmp_path / "sudo.sh"
    # stands in for `sudo -n`: `tee <driver>/unbind|bind` with the device name on stdin moves the driver link
    sudo.write_text(
        "#!/usr/bin/env bash\n[ \"$1\" = tee ] || exit 9\nf=$2; d=$(cat); sysd=%s\n"
        "dev=$sysd/bus/i2c/devices/$d\n"
        "case $f in */unbind) rm -f \"$dev/driver\" ;; */bind) ln -s \"$(dirname \"$f\")\" \"$dev/driver\" ;; esac\n"
        % sysd)
    sudo.chmod(0o755)
    env = {**os.environ, "FC_SYS": str(sysd), "FC_SUDO": str(sudo), "FC_RUN": str(tmp_path / "run")}
    p = subprocess.run(["bash", SCRIPT, *args], capture_output=True, text=True, env=env)
    return p.returncode, json.loads(p.stdout.strip().splitlines()[-1])


def test_off_unbinds_and_on_binds_back(tmp_path):
    sysd, drv, dev = fake_sys(tmp_path)
    assert run(tmp_path, sysd, "status")[1]["touch"] == "on"
    rc, r = run(tmp_path, sysd, "off")
    assert rc == 0 and r == {"ok": True, "touch": "off", "devices": "1-005d"}
    assert not (dev / "driver").exists()
    assert run(tmp_path, sysd, "off")[1]["touch"] == "off"          # again: no-op
    assert run(tmp_path, sysd, "status")[1]["touch"] == "off"
    rc, r = run(tmp_path, sysd, "on")
    assert rc == 0 and r["touch"] == "on" and (dev / "driver").resolve() == drv.resolve()
    assert not (tmp_path / "run" / "touch_unbound").exists()
    assert run(tmp_path, sysd, "on")[1]["touch"] == "on"            # again: no-op


def test_absent_or_other_driver_is_left_alone(tmp_path):
    sysd = tmp_path / "sys"
    (sysd / "bus" / "i2c" / "devices").mkdir(parents=True)
    assert run(tmp_path, sysd, "off") == (0, {"ok": True, "touch": "absent", "devices": ""})
    assert run(tmp_path, sysd, "on") == (0, {"ok": True, "touch": "absent", "devices": ""})
    sysd2, _drv, dev = fake_sys(tmp_path / "b", addr="0014", driver="some-other-chip")
    assert run(tmp_path / "b", sysd2, "off")[1]["touch"] == "absent" and (dev / "driver").exists()
    sysd3, _drv, dev3 = fake_sys(tmp_path / "c", addr="0014", driver="Goodix-TS")   # GT911's other address
    assert run(tmp_path / "c", sysd3, "off")[1]["touch"] == "off" and not (dev3 / "driver").exists()


def test_failed_unbind_reports_error(tmp_path):
    sysd, _drv, dev = fake_sys(tmp_path)
    env = {**os.environ, "FC_SYS": str(sysd), "FC_SUDO": "false", "FC_RUN": str(tmp_path / "run")}
    p = subprocess.run(["bash", SCRIPT, "off"], capture_output=True, text=True, env=env)
    r = json.loads(p.stdout.strip())
    assert p.returncode == 1 and not r["ok"] and r["touch"] == "on" and "sudo" in r["error"]

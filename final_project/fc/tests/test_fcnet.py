"""fc/tools/fcnet.py and run.sh --venue with a fake ssh (no network, no robots)."""
import json
import re
import os
import subprocess
from pathlib import Path

import pytest

from fc.tools import fcnet

FC = Path(__file__).resolve().parents[1]
VENUES = json.loads((FC / "config" / "venues.json").read_text())
ROBOTS = [{"id": "blue", "host": "mts"}, {"id": "red", "host": "pupper-red"}]


def status(ssid="Stanford Visitor", addr="10.31.0.20/21", ts="100.102.191.86", portal=""):
    return {"ok": True, "cmd": "status", "ssid": ssid, "addr": addr, "ip": addr.split("/")[0], "online": not portal,
            "portal": portal, "radio": "enabled", "tailscale": {"up": True, "ip": ts}}


class FakeSsh:
    """host -> net.sh JSON (or None = unreachable); records every (host, remote, stdin)."""

    def __init__(self, replies):
        self.replies, self.calls = replies, []

    def __call__(self, host, remote, stdin=None, timeout=25):
        self.calls.append((host, remote, stdin))
        r = self.replies.get(host)
        if r is None:
            return 255, "", f"ssh: connect to host {host} port 22: Operation timed out"
        return 0, ("started\n" if "setsid" in remote else json.dumps(r) + "\n"), ""


def config(tmp_path):
    (tmp_path / "robots.json").write_text(json.dumps(ROBOTS + [{"id": "sim", "host": ""}]))
    (tmp_path / "venues.json").write_text(json.dumps(VENUES))
    return tmp_path


def test_venues_file_has_the_demo_order():
    coda = VENUES["venues"]["coda"]
    assert coda["ssids"] == ["TP-Link_03CC", "TP-Link_03CC_5G", "Stanford Visitor"] and coda["control"] == "lan"
    assert VENUES["venues"]["eduroam"]["ssids"][:2] == ["eduroam", "TP-Link_03CC"]     # the backup, then the router
    assert not [s for v in VENUES["venues"].values() for s in v["ssids"] if "TBD" in s]   # no placeholder left
    assert not re.search(r"pass|psk|secret", json.dumps(VENUES["venues"]), re.I)   # names only: passwords are typed
    assert VENUES["venues"]["tailscale"]["control"] == "tailscale"
    assert {"blue", "red"} <= set(VENUES["robots"])


def test_same_subnet_uses_the_wifi_address():
    st = {**status(), "via": "mts"}
    assert fcnet.control_addr("blue", st, VENUES["venues"]["visitor"], VENUES, src=lambda ip: "10.31.4.7") == \
        ("10.31.0.20", "lan", None)


def test_other_subnet_falls_back_to_tailscale_with_a_warning():
    st = {**status(addr="10.5.6.112/24"), "via": "mts"}
    addr, how, warn = fcnet.control_addr("blue", st, VENUES["venues"]["coda"], VENUES, src=lambda ip: "10.31.4.7")
    assert (addr, how) == ("100.102.191.86", "tailscale") and "not on blue's network" in warn


def test_unreachable_robot_gets_no_udp_host_so_the_link_ranks_lan_first():
    """Dec 2: an ssh blip passed Tailscale (stopped on the Mac) as --udp-host; the link sent to it alone for good.
    Now the robot gets no --udp-host and the link tries its candidates (robots.json udp_host first)."""
    st = {"ok": False, "via": None, "msg": "timed out"}
    addr, how, warn = fcnet.control_addr("red", st, VENUES["venues"]["coda"], VENUES, src=lambda ip: None)
    assert (addr, how) == ("", "") and "unreachable" in warn and "100.92.219.105" in warn
    ssh = FakeSsh({"mts": status()})                                   # red does not answer ssh
    logs = []
    out = fcnet.resolve(ROBOTS, VENUES, "coda", run=ssh, src=lambda ip: "10.31.4.7", log=logs.append)
    assert out == ["--udp-host", "blue=10.31.0.20"] and any("red unreachable" in s for s in logs)


def test_tailscale_venue_always_uses_tailscale():
    st = {**status(), "via": "mts"}
    assert fcnet.control_addr("blue", st, VENUES["venues"]["tailscale"], VENUES, src=lambda ip: "10.31.4.7")[:2] == \
        ("100.102.191.86", "tailscale")


def test_net_falls_back_to_mdns_and_names_the_host():
    ssh = FakeSsh({"pi@mts.local": status()})
    st = fcnet.net(ROBOTS[0], VENUES, "status", run=ssh)
    assert st["via"] == "pi@mts.local" and [c[0] for c in ssh.calls] == ["mts", "pi@mts.local"]


def test_resolve_gives_udp_host_args(tmp_path):
    ssh = FakeSsh({"mts": status(), "pupper-red": status(addr="10.31.0.21/21", ts="100.92.219.105")})
    logs = []
    out = fcnet.resolve(ROBOTS, VENUES, "coda", run=ssh, src=lambda ip: "10.31.4.7", log=logs.append)
    assert out == ["--udp-host", "blue=10.31.0.20", "--udp-host", "red=10.31.0.21"]
    text = "\n".join(logs)
    assert "fallback 'Stanford Visitor'" in text and "placeholder SSID" not in text   # coda = the owner's router


def test_resolve_warns_when_robots_are_on_different_networks():
    ssh = FakeSsh({"mts": status(), "pupper-red": status(ssid="TP-Link_03CC_5G", addr="10.5.6.37/24", ts="100.92.219.105")})
    logs = []
    out = fcnet.resolve(ROBOTS, VENUES, "visitor", run=ssh, src=lambda ip: "10.31.4.7", log=logs.append)
    assert out[-1] == "red=100.92.219.105" and any("different networks" in s for s in logs)


def test_unknown_venue_is_refused():
    with pytest.raises(SystemExit, match="unknown venue"):
        fcnet.resolve(ROBOTS, VENUES, "moon", run=FakeSsh({}), log=lambda s: None)


def test_prefer_sends_the_venue_order_quoted(tmp_path, capsys):
    ssh = FakeSsh({"mts": {"ok": True, "changed": [], "missing": []}, "pupper-red": {"ok": True, "changed": []}})
    assert fcnet.main(["prefer", "visitor"], run=ssh, config=config(tmp_path)) == 0
    assert {c[1] for c in ssh.calls} == {"bash ~/fc-v1/robot/net.sh prefer 'Stanford Visitor' TP-Link_03CC TP-Link_03CC_5G"}


def test_add_sends_the_password_on_stdin_only(tmp_path, capsys):
    ssh = FakeSsh({"mts": {"ok": True, "file": "f", "priority": 0}, "pupper-red": {"ok": True, "file": "f"}})
    rc = fcnet.main(["add", "CODA Guest", "--priority", "100"], run=ssh, ask=lambda prompt: "Zq7-kd-wX9",
                    config=config(tmp_path))
    assert rc == 0 and len(ssh.calls) == 2
    for host, remote, stdin in ssh.calls:
        assert remote == "bash ~/fc-v1/robot/net.sh add 'CODA Guest' --priority 100" and stdin == "Zq7-kd-wX9\n"
    assert "Zq7" not in capsys.readouterr().out


def test_add_with_mismatched_passwords_changes_nothing(tmp_path):
    answers = iter(["first-password", "second-password"])
    ssh = FakeSsh({})
    with pytest.raises(SystemExit, match="differ"):
        fcnet.main(["add", "CODA"], run=ssh, ask=lambda p: next(answers), config=config(tmp_path))
    assert ssh.calls == []


def test_bad_ssid_is_refused_before_ssh(tmp_path):
    ssh = FakeSsh({})
    with pytest.raises(SystemExit, match="bad SSID"):
        fcnet.main(["join", 'a"b'], run=ssh, config=config(tmp_path))
    assert ssh.calls == []


def test_up_runs_detached_and_polls_the_result():
    ssh = FakeSsh({"mts": {**status(), "msg": "joined 'Stanford Visitor'"}})
    st = fcnet.detached(ROBOTS[0], VENUES, "up 'Stanford Visitor'", run=ssh, sleep=lambda s: None,
                        drop=lambda h: None)
    assert st["via"] == "mts" and "joined" in st["msg"]
    assert "setsid nohup bash net.sh up 'Stanford Visitor'" in ssh.calls[0][1] and "cat " in ssh.calls[1][1]


def test_run_sh_venue_becomes_udp_host_args(tmp_path):
    venv = tmp_path / "venv"
    (venv / "bin").mkdir(parents=True)
    py = venv / "bin" / "python"
    py.write_text("""#!/usr/bin/env bash
[ "$1" = - ] && exit 0                                     # run.sh's pinned-package check
if [ "$2" = fc.tools.fcnet ]; then echo "$*" >> %s; printf -- '--udp-host\\nblue=10.31.0.20\\n'; exit 0; fi
printf '%%s\\n' "$@"
""" % (tmp_path / "fcnet.log"))
    py.chmod(0o755)
    p = subprocess.run(["bash", str(FC / "run.sh"), "camera", "--venue", "coda", "--robots", "blue",
                        "--udp-host", "blue=1.2.3.4"], capture_output=True, text=True,
                       env={**os.environ, "FC_VENV": str(venv)}, timeout=30)
    assert p.returncode == 0, p.stderr
    assert p.stdout.split() == ["-m", "fc.app", "--source", "camera", "--udp-host", "blue=10.31.0.20",
                                "--robots", "blue", "--udp-host", "blue=1.2.3.4"]   # by-hand flag last: wins
    assert (tmp_path / "fcnet.log").read_text().split() == ["-m", "fc.tools.fcnet", "resolve", "coda", "--robots", "blue"]


def test_add_eduroam_sends_the_password_then_the_ca_on_stdin(tmp_path, capsys):
    ca = tmp_path / "stanford-ca.pem"
    ca.write_text("-----BEGIN CERTIFICATE-----\nMIIBfake\n-----END CERTIFICATE-----\n")
    ssh = FakeSsh({"mts": {"ok": True, "file": "f", "cert_check": "domain stanford.edu, CA x"},
                   "pupper-red": {"ok": True, "file": "f", "cert_check": "domain stanford.edu, CA x"}})
    prompts = []
    rc = fcnet.main(["add", "eduroam", "--eap", "sunet@stanford.edu", "--domain", "stanford.edu", "--ca-cert", str(ca)],
                    run=ssh, ask=lambda p: prompts.append(p) or "Zq7 kd-wX9", config=config(tmp_path))
    assert rc == 0 and prompts[0] == "password for sunet@stanford.edu on eduroam: " and len(ssh.calls) == 2
    for _, remote, stdin in ssh.calls:
        assert remote == ("bash ~/fc-v1/robot/net.sh add eduroam --eap sunet@stanford.edu --domain stanford.edu"
                          " --ca-cert -")
        assert stdin == "Zq7 kd-wX9\n" + ca.read_text()
    out = capsys.readouterr().out
    assert "Zq7" not in out and "server check: domain stanford.edu" in out


@pytest.mark.parametrize("args,why", [
    (["--eap", "sunet@stanford.edu"], "needs --domain"),
    (["--domain", "stanford.edu"], "need --eap"),
    (["--eap", "sunet@stanford.edu", "--domain", "x.edu; rm -rf ~"], "bad --domain"),
    (["--eap", "sunet stanford", "--domain", "stanford.edu"], "bad --eap"),
    (["--eap", "sunet@stanford.edu", "--no-cert-check", "--domain", "stanford.edu"], "contradicts"),
    (["--eap", "sunet@stanford.edu", "--domain", "stanford.edu", "--ca-cert", "/nonexistent.pem"], "--ca-cert"),
])
def test_add_eduroam_refuses_before_asking_or_ssh(tmp_path, args, why):
    ssh, asked = FakeSsh({}), []
    with pytest.raises(SystemExit, match=why):
        fcnet.main(["add", "eduroam", *args], run=ssh, ask=lambda p: asked.append(p) or "pw", config=config(tmp_path))
    assert ssh.calls == [] and asked == []


def test_eduroam_venue_controls_over_tailscale():
    v = VENUES["venues"]["eduroam"]
    assert v["ssids"][0] == "eduroam" and v["control"] == "tailscale"


def test_forget_runs_detached_on_every_robot(tmp_path):
    ssh = FakeSsh({"mts": {"ok": True, "cmd": "forget", "deleted": 1}, "pupper-red": {"ok": True, "deleted": 1}})
    assert fcnet.main(["forget", "eduroam"], run=ssh, config=config(tmp_path)) == 0
    starts = [c[1] for c in ssh.calls if "setsid" in c[1]]
    assert len(starts) == 2 and all("bash net.sh forget eduroam >" in s for s in starts)

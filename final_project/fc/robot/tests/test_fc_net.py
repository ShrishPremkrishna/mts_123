"""net.sh against a fake NetworkManager (nmcli), sudo, tailscale, ip and curl (no network, no root)."""
import json
import os
import stat
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "..", "net.sh")
PSK = "Zq7 kd\\wX9"   # space + backslash: exercises the keyfile escapes

FAKE_NMCLI = r'''#!/usr/bin/env python3
import json, os, sys
S = os.environ["FAKE_STATE"]
st = json.load(open(S))
a = sys.argv[1:]
open(os.environ["FAKE_ARGV"], "a").write("nmcli " + " ".join(a) + "\n")
def save(): json.dump(st, open(S, "w"))
def esc(s): return s.replace("\\", "\\\\").replace(":", "\\:")
def find(u): return next(p for p in st["profiles"] if p["uuid"] == u)
if a[:2] == ["radio", "wifi"]:
    if a[2:] == ["on"]: st["radio"] = "enabled"; save()
    else: print(st["radio"])
elif a[:4] == ["-t", "-f", "UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,FILENAME,NAME", "connection"]:
    for p in st["profiles"]:
        print(":".join([p["uuid"], p.get("type", "802-11-wireless"), "yes" if p.get("ac", True) else "no",
                        str(p["prio"]), esc(p["file"]), esc(p["id"])]))
elif a[:2] == ["-g", "802-11-wireless.ssid"]:
    print(esc(find(a[-1]).get("ssid", "")))
elif a[:2] == ["connection", "modify"]:
    p = find(a[3]); kv = dict(zip(a[4::2], a[5::2]))
    p["prio"] = int(kv.get("connection.autoconnect-priority", p["prio"]))
    if "connection.autoconnect" in kv: p["ac"] = kv["connection.autoconnect"] == "yes"
    save()
elif a[:2] == ["connection", "load"]:
    kf = {}; sec = None
    for line in open(a[2]).read().splitlines():
        if line.startswith("["): sec = line.strip("[]")
        elif "=" in line: k, v = line.split("=", 1); kf[sec + "." + k] = v
    st["profiles"] = [p for p in st["profiles"] if p["uuid"] != kf["connection.uuid"]]
    st["profiles"].append({"uuid": kf["connection.uuid"], "id": kf["connection.id"], "ssid": kf["wifi.ssid"],
                           "prio": int(kf["connection.autoconnect-priority"]), "file": a[2], "psk": kf.get("wifi-security.psk")})
    save()
elif a[:2] == ["connection", "delete"]:
    st["profiles"] = [p for p in st["profiles"] if p["uuid"] != a[3]]; save()
elif "up" in a and a[a.index("up") - 1] == "connection":
    p = find(a[a.index("uuid") + 1])
    if p["ssid"] not in st["in_range"]: sys.exit(4)
    st["active"] = p["ssid"]; save()
elif a == ["-t", "-f", "ACTIVE,SSID", "dev", "wifi"]:
    for s in st["in_range"]: print(("yes:" if s == st["active"] else "no:") + esc(s))
elif a == ["-t", "-f", "SSID", "dev", "wifi", "list"]:
    for s in st["in_range"]: print(esc(s))
elif a[:3] == ["dev", "wifi", "rescan"]:
    pass
else:
    sys.exit("fake nmcli: unhandled " + " ".join(a))
'''

PORTAL = ('<HTML><HEAD><META http-equiv="refresh" content="1; '
          'URL=http://10.1.2.3/login.html?redirect=http://captive.apple.com/hotspot-detect.html"></HEAD></HTML>')


def make_env(tmp_path, profiles, *, active="TP-Link_03CC_5G", in_range=("TP-Link_03CC_5G", "Stanford Visitor"),
             radio="enabled", sudo_ok=True, portal=False):
    nm_dir = tmp_path / "system-connections"
    nm_dir.mkdir()
    state = tmp_path / "state.json"
    state.write_text(json.dumps({"radio": radio, "active": active, "in_range": list(in_range), "profiles": profiles}))
    online = tmp_path / "online"
    if not portal:
        online.write_text("1")
    argv = tmp_path / "argv.log"
    bins = {
        "nmcli": FAKE_NMCLI,
        "sudo": (f'#!/bin/sh\necho "sudo $*" >> {argv}\n[ "$1" = -n ] && shift\n'
                 + ('exec "$@"\n' if sudo_ok else 'echo "sudo: a password is required" >&2; exit 1\n')),
        "tailscale": '#!/bin/sh\necho \'{"BackendState":"Running","Self":{"TailscaleIPs":["100.92.219.105","fd7a::1"]}}\'\n',
        "ip": '#!/bin/sh\necho "3: wlan0    inet 10.5.6.37/24 brd 10.5.6.255 scope global dynamic wlan0"\n',
        "hostname": "#!/bin/sh\necho pupper-red\n",
        "sleep": "#!/bin/sh\nexit 0\n",   # net.sh waits 3 s after a rescan; nothing to wait for here
        "journalctl": f"#!/bin/sh\ncat {tmp_path / 'journal'} 2>/dev/null\n",   # wpa_supplicant's log
        "curl": (f'#!/usr/bin/env bash\necho "curl $*" >> {argv}\n'
                 f'if [[ " $* " == *" -X POST "* ]]; then echo 1 > {online}; exit 0; fi\n'
                 f"if [ -f {online} ]; then echo '<HTML><HEAD><TITLE>Success</TITLE></HEAD></HTML>'; "
                 f"else echo '{PORTAL}'; fi\n"),
    }
    bindir = tmp_path / "bin"
    bindir.mkdir()
    for name, body in bins.items():
        (bindir / name).write_text(body)
        (bindir / name).chmod(0o755)
    env = {**os.environ, "PATH": f"{bindir}:{os.environ['PATH']}", "FAKE_STATE": str(state), "FAKE_ARGV": str(argv),
           "FC_NM_DIR": str(nm_dir), "FC_CA_DIR": str(tmp_path / "fc-certs"), "FC_JOIN_WAIT": "0", "FC_CURL": str(bindir / "curl")}
    return env, state, argv, nm_dir


def run(env, *args, stdin=""):
    p = subprocess.run(["bash", SCRIPT, *args], input=stdin, capture_output=True, text=True, env=env, timeout=60)
    lines = p.stdout.strip().splitlines()
    return p.returncode, (json.loads(lines[-1]) if lines else None), p.stdout + p.stderr


def prof(uuid, name, prio=0, ssid=None, file=None, **kw):
    return {"uuid": uuid, "id": name, "ssid": ssid or name, "prio": prio,
            "file": file or f"/etc/NetworkManager/system-connections/{name}.nmconnection", **kw}


BASE = [prof("u-pre", "preconfigured", 10, ssid="Shrish iPhone"), prof("u-tp", "TP-Link_03CC_5G"),
        prof("u-vis", "Stanford Visitor"), prof("u-stan", "Stanford"), prof("u-col", "a:b", ssid="cafe:net"),
        {"uuid": "u-eth", "id": "Wired connection 1", "type": "802-3-ethernet", "prio": 0, "file": "/x"}]


def state_of(state):
    return {p["id"]: p for p in json.loads(state.read_text())["profiles"]}


def test_status_reports_network_tailscale_and_profiles(tmp_path):
    env, *_ = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "status")
    assert rc == 0 and r["ok"] and r["ssid"] == "TP-Link_03CC_5G" and r["radio"] == "enabled"
    assert r["addr"] == "10.5.6.37/24" and r["ip"] == "10.5.6.37" and r["online"] is True and r["portal"] == ""
    assert r["tailscale"] == {"up": True, "ip": "100.92.219.105"} and r["host"] == "pupper-red"
    by_id = {p["id"]: p for p in r["profiles"]}
    assert "Wired connection 1" not in by_id                              # Wi-Fi only
    assert by_id["a:b"]["ssid"] == "cafe:net" and by_id["preconfigured"]["priority"] == 10   # nmcli escapes undone


def test_status_shows_the_captive_portal(tmp_path):
    env, *_ = make_env(tmp_path, BASE, active="Stanford Visitor", portal=True)
    rc, r, _ = run(env, "status")
    assert rc == 0 and r["online"] is False and r["portal"].startswith("http://10.1.2.3/login.html")


def test_prefer_orders_the_venue_networks_and_is_idempotent(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE + [prof("u-old", "Old venue", 100)])
    rc, r, _ = run(env, "prefer", "Stanford Visitor", "TP-Link_03CC_5G")
    assert rc == 0 and r["ok"] and r["missing"] == []
    s = state_of(state)
    assert s["Stanford Visitor"]["prio"] == 100 and s["TP-Link_03CC_5G"]["prio"] == 90
    assert s["Old venue"]["prio"] == 0           # an earlier prefer's network steps down
    assert s["preconfigured"]["prio"] == 10 and s["Stanford"]["prio"] == 0   # outside the 50-100 band: untouched
    rc, r, _ = run(env, "prefer", "Stanford Visitor", "TP-Link_03CC_5G")
    assert rc == 0 and r["changed"] == []


def test_prefer_reports_a_network_not_saved_yet(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "prefer", "CODA-Guest", "Stanford Visitor")
    assert rc == 1 and r["ok"] is False and r["missing"] == ["CODA-Guest"]
    assert state_of(state)["Stanford Visitor"]["prio"] == 90     # the rest still applied


def test_prefer_without_sudo_refuses_clearly(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE, sudo_ok=False)
    rc, r, _ = run(env, "prefer", "Stanford Visitor")
    assert rc == 1 and "passwordless sudo" in r["msg"] and state_of(state)["Stanford Visitor"]["prio"] == 0


def test_add_keeps_the_password_out_of_argv_and_output(tmp_path):
    env, state, argv, nm_dir = make_env(tmp_path, BASE)
    rc, r, out = run(env, "add", "CODA Guest", "--priority", "100", stdin=PSK + "\n")
    assert rc == 0 and r["ok"] and r["security"] == "wpa-psk" and r["priority"] == 100 and r["in_range"] is False
    path = nm_dir / "fc-CODA_Guest.nmconnection"
    assert r["file"] == str(path) and stat.S_IMODE(path.stat().st_mode) == 0o600
    assert "psk=Zq7\\skd\\\\wX9" in path.read_text()        # GKeyFile escapes
    assert "[wifi]\nmode=infrastructure\nssid=CODA Guest\npowersave=2\n" in path.read_text()   # power save off
    assert state_of(state)["CODA Guest"]["prio"] == 100
    for secret in ("Zq7", "wX9"):
        assert secret not in argv.read_text() and secret not in out


def test_readd_keeps_uuid_and_priority(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE)
    run(env, "add", "CODA Guest", stdin=PSK + "\n")
    run(env, "prefer", "CODA Guest")
    uuid = state_of(state)["CODA Guest"]["uuid"]
    rc, r, _ = run(env, "add", "CODA Guest", stdin="another-password\n")
    assert rc == 0 and r["priority"] == 100 and state_of(state)["CODA Guest"]["uuid"] == uuid


def test_add_over_a_touchscreen_profile_needs_replace(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "add", "TP-Link_03CC_5G", stdin=PSK + "\n")
    assert rc == 1 and "--replace" in r["msg"] and state_of(state)["TP-Link_03CC_5G"]["uuid"] == "u-tp"
    rc, r, _ = run(env, "add", "TP-Link_03CC_5G", "--replace", stdin=PSK + "\n")
    assert rc == 0 and r["replaced"] is True and state_of(state)["TP-Link_03CC_5G"]["uuid"] != "u-tp"


@pytest.mark.parametrize("args,stdin,why", [
    (["CODA"], "short\n", "8-63"),
    (["CODA", "hunter2222"], "", "unknown option"),        # a password in argv is refused, not used
    (["bad\"ssid"], PSK + "\n", "bad SSID"),
    (["CODA", "--priority", "x"], PSK + "\n", "0-999"),
])
def test_add_refuses(tmp_path, args, stdin, why):
    env, _, argv, nm_dir = make_env(tmp_path, BASE)
    rc, r, out = run(env, "add", *args, stdin=stdin)
    assert rc == 2 and why in r["msg"] and not list(nm_dir.iterdir())
    assert "hunter2222" not in out


def test_add_open_network(tmp_path):
    env, state, _, nm_dir = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "add", "Guest WiFi", "--open")
    assert rc == 0 and r["security"] == "open" and "wifi-security" not in (nm_dir / "fc-Guest_WiFi.nmconnection").read_text()


def test_join_visitor_presses_accept(tmp_path):
    env, state, argv, _ = make_env(tmp_path, BASE, portal=True)
    rc, r, _ = run(env, "join", "Stanford Visitor")
    assert rc == 0 and r["ssid"] == "Stanford Visitor" and r["online"] is True and "accepted" in r["msg"]
    assert "buttonClicked=4" in argv.read_text()


def test_join_turns_the_radio_on_and_reports_out_of_range(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE, radio="disabled")
    rc, r, _ = run(env, "join", "Stanford")
    assert rc == 1 and "could not connect" in r["msg"] and json.loads(state.read_text())["radio"] == "enabled"
    rc, r, _ = run(env, "join", "Nowhere")
    assert rc == 1 and "no saved profile" in r["msg"]


def test_up_prefers_then_joins_the_first_network_in_range(tmp_path):
    env, state, *_ = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "up", "CODA-Guest", "Stanford Visitor", "TP-Link_03CC_5G")
    assert rc == 0 and r["ssid"] == "Stanford Visitor" and "not saved" in r["msg"] and "joined" in r["msg"]
    assert state_of(state)["Stanford Visitor"]["prio"] == 90 and state_of(state)["TP-Link_03CC_5G"]["prio"] == 80
    rc, r, _ = run(env, "up", "Stanford Visitor", "TP-Link_03CC_5G")
    assert rc == 0 and "already on" in r["msg"]


def test_up_with_nothing_in_range_fails(tmp_path):
    env, *_ = make_env(tmp_path, BASE, in_range=())
    rc, r, _ = run(env, "up", "Stanford Visitor")
    assert rc == 1 and "none of the listed networks" in r["msg"]


def test_visitor_status_still_works_when_executed(tmp_path):
    env, *_ = make_env(tmp_path, BASE, active="Stanford Visitor")
    p = subprocess.run(["bash", os.path.join(HERE, "..", "visitor.sh"), "status"], capture_output=True, text=True,
                       env=env, timeout=30)
    assert p.returncode == 0 and json.loads(p.stdout)["ssid"] == "Stanford Visitor"


# eduroam (WPA-Enterprise / 802.1X): a personal login, so the server's certificate must be checked
EAP = ["eduroam", "--eap", "sunet@stanford.edu"]
PEM = "-----BEGIN CERTIFICATE-----\nMIIBfakeCAcert0123456789abcdef\n-----END CERTIFICATE-----\n"


def test_add_eduroam_keeps_the_password_secret_and_checks_the_server(tmp_path):
    env, state, argv, nm_dir = make_env(tmp_path, BASE)
    rc, r, out = run(env, "add", *EAP, "--domain", "stanford.edu", stdin=PSK + "\n")
    assert rc == 0 and r["security"] == "wpa-eap" and r["identity"] == "sunet@stanford.edu"
    assert r["cert_check"] == "domain stanford.edu, system CAs"
    path = nm_dir / "fc-eduroam.nmconnection"
    text = path.read_text()
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    assert ("[wifi-security]\nkey-mgmt=wpa-eap\n\n[802-1x]\neap=peap;\nidentity=sunet@stanford.edu\n"
            "phase2-auth=mschapv2\npassword-flags=0\npassword=Zq7\\skd\\\\wX9\n"
            "domain-suffix-match=stanford.edu\nsystem-ca-certs=true\n[ipv4]") in text
    assert "powersave=2" in text and "psk=" not in text
    assert state_of(state)["eduroam"]["ssid"] == "eduroam"
    for secret in ("Zq7", "wX9"):
        assert secret not in argv.read_text() and secret not in out


def test_add_eduroam_with_a_ca_certificate_after_the_password(tmp_path):
    env, _, argv, nm_dir = make_env(tmp_path, BASE)
    rc, r, out = run(env, "add", *EAP, "--domain", "radius.stanford.edu", "--ca-cert", "-", "--anon",
                     "anonymous@stanford.edu", stdin=PSK + "\n" + PEM)
    ca = tmp_path / "fc-certs" / "fc-eduroam-ca.pem"
    assert rc == 0 and r["cert_check"] == f"domain radius.stanford.edu, CA {ca}"
    assert ca.read_text() == PEM and stat.S_IMODE(ca.stat().st_mode) == 0o644
    text = (nm_dir / "fc-eduroam.nmconnection").read_text()
    assert "anonymous-identity=anonymous@stanford.edu\n" in text and f"ca-cert={ca}\n" in text
    assert "system-ca-certs" not in text and "Zq7" not in argv.read_text() + out


def test_add_eduroam_without_a_cert_check_says_so(tmp_path):
    env, _, _, nm_dir = make_env(tmp_path, BASE)
    rc, r, _ = run(env, "add", *EAP, "--no-cert-check", "--eap-method", "ttls", "--phase2", "pap", stdin=PSK + "\n")
    text = (nm_dir / "fc-eduroam.nmconnection").read_text()
    assert rc == 0 and r["cert_check"] == "off" and "eap=ttls;" in text and "phase2-auth=pap" in text
    assert "domain-suffix-match" not in text and "ca-cert" not in text


@pytest.mark.parametrize("args,stdin,why", [
    (EAP, PSK + "\n", "--domain"),                                          # no silent "trust any server"
    (["eduroam", "--domain", "stanford.edu"], PSK + "\n", "need --eap"),
    (EAP + ["--domain", "stanford.edu", "--no-cert-check"], PSK + "\n", "contradicts"),
    (EAP + ["--domain", "stanford.edu", "--open"], "", "do not go together"),
    (["eduroam", "--eap", "sunet stanford"], PSK + "\n", "bad --eap user"),
    (EAP + ["--domain", "stanford.edu;x"], PSK + "\n", "bad --domain"),
    (EAP + ["--domain", "stanford.edu", "--eap-method", "tls"], PSK + "\n", "peap or ttls"),
    (EAP + ["--domain", "stanford.edu"], "\n", "1-256"),
    (EAP + ["--domain", "stanford.edu", "--ca-cert", "-"], PSK + "\nnot a certificate\n", "not a PEM"),
    (EAP + ["--domain", "stanford.edu", "--ca-cert", "/nonexistent.pem"], PSK + "\n", "no readable file"),
])
def test_add_eduroam_refuses(tmp_path, args, stdin, why):
    env, state, _, nm_dir = make_env(tmp_path, BASE)
    rc, r, out = run(env, "add", *args, stdin=stdin)
    assert rc == 2 and why in r["msg"], r
    assert not list(nm_dir.iterdir()) and not (tmp_path / "fc-certs").exists() and "eduroam" not in state_of(state)
    assert "Zq7" not in out


@pytest.mark.parametrize("journal,want", [
    ("CTRL-EVENT-EAP-PEER-CERT depth=0 subject='/CN=radius.example.org' hash=ab\n"
     "CTRL-EVENT-EAP-TLS-CERT-ERROR reason=1 depth=0 subject='/CN=radius.example.org' err='Domain suffix mismatch'\n",
     "server certificate refused (Domain suffix mismatch): /CN=radius.example.org"),
    ("CTRL-EVENT-EAP-PEER-CERT depth=0 subject='/CN=idp.stanford.edu' hash=ab\nCTRL-EVENT-EAP-FAILURE EAP authentication failed\n",
     "certificate accepted (/CN=idp.stanford.edu) but the server refused the user name or password"),
    ("", "right password?)"),                                                # no log: the plain message
])
def test_failed_eduroam_join_says_why(tmp_path, journal, want):
    env, _, _, _ = make_env(tmp_path, BASE, in_range=("eduroam",))
    run(env, "add", *EAP, "--domain", "stanford.edu", stdin=PSK + "\n")
    (tmp_path / "journal").write_text(journal)
    st = json.loads((tmp_path / "state.json").read_text())
    st["in_range"] = []                                                       # the fake nmcli fails "up" out of range
    (tmp_path / "state.json").write_text(json.dumps(st))
    rc, r, _ = run(env, "join", "eduroam")
    assert rc == 1 and r["msg"].endswith(want), r["msg"]


def test_forget_deletes_only_the_saved_profile_and_its_ca(tmp_path):
    env, state, _, nm_dir = make_env(tmp_path, BASE)
    run(env, "add", *EAP, "--domain", "stanford.edu", "--ca-cert", "-", stdin=PSK + "\n" + PEM)
    assert (tmp_path / "fc-certs" / "fc-eduroam-ca.pem").exists()
    run(env, "add", "eduroam5", "--eap", "sunet@stanford.edu", "--domain", "stanford.edu", stdin=PSK + "\n")
    rc, r, _ = run(env, "forget", "eduroam")
    assert rc == 0 and r["deleted"] == 1 and "eduroam" not in state_of(state) and "eduroam5" in state_of(state)
    assert not (tmp_path / "fc-certs" / "fc-eduroam-ca.pem").exists()
    assert not (nm_dir / "fc-eduroam.nmconnection").exists() and (nm_dir / "fc-eduroam5.nmconnection").exists()
    rc, r, _ = run(env, "forget", "eduroam")
    assert rc == 0 and r["deleted"] == 0                                    # idempotent

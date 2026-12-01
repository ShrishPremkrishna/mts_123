"""visitor.sh against a fake curl standing in for Stanford Visitor's Cisco sign-in page (no network)."""
import json
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "..", "visitor.sh")
REDIRECT = ('<HTML><HEAD><TITLE> Web Authentication Redirect</TITLE><META http-equiv="refresh" '
            'content="1; URL=http://10.1.2.3/login.html?redirect=http://captive.apple.com/hotspot-detect.html"></HEAD></HTML>')


def run(tmp_path, *args, accept_works=True, online=False):
    state = tmp_path / "online"
    if online:
        state.write_text("1")
    log = tmp_path / "posts"
    curl = tmp_path / "curl"
    curl.write_text(f"""#!/usr/bin/env bash
if [[ " $* " == *" -X POST "* ]]; then echo "$*" >> {log}; {'echo 1 > ' + str(state) if accept_works else 'true'}; exit 0; fi
if [ -f {state} ]; then echo '<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>'; else echo '{REDIRECT}'; fi
""")
    curl.chmod(0o755)
    nmcli = tmp_path / "nmcli"
    nmcli.write_text("#!/usr/bin/env bash\ncase \"$*\" in 'radio wifi') echo enabled ;; *) echo 'yes:Stanford Visitor' ;; esac\n")
    nmcli.chmod(0o755)
    env = {**os.environ, "FC_CURL": str(curl), "PATH": f"{tmp_path}:{os.environ['PATH']}"}
    p = subprocess.run(["bash", SCRIPT, *args], capture_output=True, text=True, env=env, timeout=30)
    return p.returncode, json.loads(p.stdout.strip().splitlines()[-1]), (log.read_text() if log.exists() else "")


def test_status_reports_the_portal(tmp_path):
    rc, r, _ = run(tmp_path, "status")
    assert rc == 0 and r["online"] is False and r["portal"].startswith("http://10.1.2.3/login.html")


def test_accept_posts_the_cisco_form_and_gets_online(tmp_path):
    rc, r, posts = run(tmp_path, "accept")
    assert rc == 0 and r["online"] is True and "accepted" in r["msg"]
    assert "http://10.1.2.3/login.html" in posts and "buttonClicked=4" in posts and "--interface wlan0" in posts


def test_accept_when_already_online_does_nothing(tmp_path):
    rc, r, posts = run(tmp_path, "accept", online=True)
    assert rc == 0 and r["msg"] == "already online" and posts == ""


def test_accept_that_does_not_take_reports_failure(tmp_path):
    rc, r, _ = run(tmp_path, "accept", accept_works=False)
    assert rc == 1 and r["online"] is False and "still behind" in r["msg"]

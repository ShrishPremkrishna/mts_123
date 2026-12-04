"""fcnet: robot/net.sh on every robot over ssh at once, plus the venue address resolver for the app.

    fc/run.sh net status [VENUE]          per robot: SSID, address, online/portal, Tailscale, the control address
    fc/run.sh net add "SSID" [--priority N] [--open] [--replace]
                                          password typed once here (hidden), sent to each robot over ssh stdin only
    fc/run.sh net add eduroam --eap SUNETID@stanford.edu --domain stanford.edu [--ca-cert FILE] [--anon ID]
                                          WPA-Enterprise (802.1X); --domain makes the robot check the server's
                                          certificate (a fake hotspot cannot collect the login); FILE = CA PEM here
    fc/run.sh net prefer VENUE            autoconnect order from config/venues.json
                                          (coda: TP-Link_03CC_5G > Stanford Visitor > TP-Link_03CC)
    fc/run.sh net up VENUE                prefer + switch now to the first venue network in range, then report
    fc/run.sh net join "SSID"             switch now (Stanford Visitor: presses the sign-in ACCEPT)
    fc/run.sh net forget "SSID"           delete the profile net add saved (a personal eduroam login after use)
    fc/run.sh net radio-on
    fc/run.sh net resolve VENUE           --udp-host args for the app; fc/run.sh camera --venue VENUE uses this
    --robots blue,red                     default: every robots.json entry with a host

Each robot is reached by its robots.json ssh host (Tailscale alias), then pi@<mdns name> from venues.json. The control
address is the robot's Wi-Fi address when the laptop is on the same subnet (venue control "lan"), otherwise its
Tailscale address; a robot ssh cannot reach gets none (the app's link then tries robots.json udp_host, mDNS, the ssh
host and Tailscale, in that order, and keeps the one that answers). join/up run detached on the Pi (changing networks
drops ssh for a few seconds) and are polled.

Where it sits: a laptop-side command line tool. fc/run.sh runs it as `python -m fc.tools.fcnet` for `net ...`, and
calls `resolve` before starting the app with --venue (stdout: the --udp-host arguments one per line; notes go to
stderr). Entry points: main() and, for the tests, resolve / control_addr / net / detached.
Reads config/robots.json and config/venues.json. Child processes: one ssh per robot and attempt, the robots in
parallel (one thread each, see each()); the robot side is robot/net.sh, which answers with one JSON line.
The Wi-Fi password is read with getpass, sent on ssh's stdin only (never in a command line or a log), and is not
stored on the laptop. Only the first paragraph of this docstring is printed as --help.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import getpass
import ipaddress
import json
import re
import shlex
import socket
import subprocess
import sys
import time
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / "config"
# on the Pi: the staged robot folder, and the file a detached net.sh writes its result to
REMOTE = "~/fc-v1/robot"
RESULT = "~/fc-v1/net-last.json"
# accept-new: a robot seen at a new address (a venue router) is trusted on first contact, a changed key still fails;
# without it every new address needed a hand `ssh pi@<addr> true` first (BatchMode refuses the prompt).
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "ControlPath=none",
            "-o", "StrictHostKeyChecking=accept-new"]
# characters refused in an SSID (it is put into a shell command on the robot): backslash, double quote, backtick, $,
# control characters
SSID_BAD = re.compile(r'[\\"`$\x00-\x1f\x7f]')
# the bridge's command port; used only to ask the OS for a route (local_source), nothing is sent from here
UDP_PORT = 9870


def ssh_run(host: str, remote: str, stdin: str | None = None, timeout: float = 25) -> tuple[int, str, str]:
    """(exit code, stdout, stderr) of the shell command `remote` run on host over ssh; `stdin` text is fed to it.
    No password prompt (BatchMode) and no shared connection (ControlPath=none). A timeout comes back as exit 255.
    The tests pass their own `run` with this signature instead."""
    try:
        p = subprocess.run(["ssh", *SSH_OPTS, "--", host, remote], input=stdin, capture_output=True, text=True,
                           timeout=timeout)
    except subprocess.TimeoutExpired:
        return 255, "", f"ssh {host}: timed out"
    return p.returncode, p.stdout, p.stderr


def drop_master(host: str) -> None:
    """Close a ControlMaster socket the app's ssh may hold for host: it goes stale when the robot changes network."""
    try:
        subprocess.run(["ssh", "-O", "exit", host], capture_output=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        pass


def valid_ssid(s: str) -> str:
    """s when it is a usable SSID (1-32 bytes, no edge spaces, none of SSID_BAD); otherwise exit with the reason."""
    if not s or s != s.strip() or SSID_BAD.search(s) or len(s.encode()) > 32:
        raise SystemExit(f"bad SSID {s!r}: 1-32 bytes, no quotes, backslash, backtick, $ or edge spaces")
    return s


def load(config: Path = CONFIG) -> tuple[list[dict], dict]:
    """(the robots.json entries that have an ssh host, the whole venues.json)."""
    robots = [r for r in json.loads((config / "robots.json").read_text()) if r.get("host")]
    return robots, json.loads((config / "venues.json").read_text())


def venue_of(venues: dict, name: str) -> dict:
    """The venue's entry ({"ssids": [...], "control": "lan" | "tailscale"}); exit listing the known names if none."""
    v = venues["venues"].get(name)
    if v is None:
        raise SystemExit(f"unknown venue {name!r}; config/venues.json has {sorted(venues['venues'])}")
    return v


def hosts_for(robot: dict, venues: dict) -> list[str]:
    """ssh targets to try for a robot, in order: its robots.json host, then pi@<mDNS name> from venues.json."""
    mdns = venues.get("robots", {}).get(robot["id"], {}).get("mdns")
    return [robot["host"]] + ([f"pi@{mdns}"] if mdns else [])


def last_json(out: str) -> dict | None:
    """The last line of `out` that parses as a JSON object (net.sh's result line), or None."""
    for line in reversed(out.strip().splitlines()):
        try:
            j = json.loads(line)
        except ValueError:
            continue
        if isinstance(j, dict):
            return j
    return None


def net(robot: dict, venues: dict, args: str, stdin: str | None = None, run=ssh_run, timeout: float = 25) -> dict:
    """net.sh <args> on the robot via the first host that answers; adds "via" (the host) or explains the failure."""
    errs = []
    for h in hosts_for(robot, venues):
        rc, out, err = run(h, f"bash {REMOTE}/net.sh {args}", stdin, timeout)
        j = last_json(out)
        if j is not None:
            return {**j, "via": h}
        tail = (err.strip().splitlines() or [f"exit {rc}"])[-1]
        if "No such file" in tail:
            tail += f" (stage first: fc/robot/stage.sh {robot['host']})"
        errs.append(f"{h}: {tail}")
    return {"ok": False, "via": None, "msg": "; ".join(errs)}


def detached(robot: dict, venues: dict, args: str, run=ssh_run, wait: float = 90, poll: float = 3,
             sleep=time.sleep, drop=drop_master) -> dict:
    """Start net.sh <args> detached on the Pi (survives the ssh drop when the network changes), then poll its result."""
    start = (f"rm -f {RESULT}; cd {REMOTE} && (setsid nohup bash net.sh {args} > {RESULT} 2>/dev/null"
             f" < /dev/null &); echo started")
    hosts = hosts_for(robot, venues)
    errs = []
    for h in hosts:
        rc, out, err = run(h, start, None, 20)
        if rc == 0 and "started" in out:
            break
        errs.append(f"{h}: {(err.strip().splitlines() or [f'exit {rc}'])[-1]}")
    else:
        return {"ok": False, "via": None, "msg": "; ".join(errs)}
    # the robot may come back on a different address: ask every host each round until one has the result file
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline:
        sleep(poll)
        for h in hosts:
            rc, out, _ = run(h, f"cat {RESULT} 2>/dev/null", None, 15)
            j = last_json(out)
            if j is not None:
                drop(robot["host"])
                return {**j, "via": h}
    drop(robot["host"])
    return {"ok": False, "via": None, "msg": f"no result after {wait:.0f} s (still switching?); fc/run.sh net status"}


def local_source(ip: str) -> str | None:
    """The laptop address the OS would send UDP to ip from (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, UDP_PORT))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def control_addr(rid: str, st: dict, venue: dict, venues: dict, src=local_source) -> tuple[str, str, str | None]:
    """(address, "lan"|"tailscale"|"", warning) for the app's --udp-host; "" = pass none for this robot."""
    ts = (st.get("tailscale") or {}).get("ip") or venues.get("robots", {}).get(rid, {}).get("tailscale", "")
    if venue.get("control") == "tailscale":
        return ts, "tailscale", None
    if not st.get("via"):   # Dec 2: Tailscale passed here outranked the LAN address and was dead (Tailscale off)
        return "", "", (f"{rid} unreachable over ssh ({st.get('msg', '')}); no --udp-host: the link tries robots.json"
                        f" udp_host, mDNS, the ssh host and Tailscale {ts or '(none)'} and keeps the one that answers")
    try:
        iface = ipaddress.ip_interface(st.get("addr") or "")
    except ValueError:
        return ts, "tailscale", f"{rid} has no Wi-Fi address; control via Tailscale {ts}"
    # same subnet = the laptop address the OS would send from lies inside the robot's network (addr is ip/prefix)
    me = src(str(iface.ip))
    if me and ipaddress.ip_address(me) in iface.network:
        return str(iface.ip), "lan", None
    return ts, "tailscale", (f"laptop ({me or 'no route'}) is not on {rid}'s network {iface.network}"
                             f" ('{st.get('ssid', '')}'): control via Tailscale {ts} (relayed, slower)")


def venue_notes(rid: str, st: dict, name: str, venue: dict) -> list[str]:
    """Hints for the operator from one robot's status: on no Wi-Fi, on a network that is not the venue's, on a
    fallback (not the venue's first), behind a sign-in page; each with the command that fixes it. [] if the robot was
    not reached."""
    notes, ssids, s = [], venue.get("ssids", []), st.get("ssid") or ""
    if not st.get("via"):
        return notes
    if not s:
        notes.append(f"{rid} is on no Wi-Fi (radio {st.get('radio', '?')}): fc/run.sh net up {name}")
    elif ssids and s not in ssids:
        notes.append(f"{rid} is on '{s}', not a {name} network {ssids}: fc/run.sh net up {name}")
    elif ssids and s != ssids[0]:
        notes.append(f"{rid} is on fallback '{s}' ({name} prefers '{ssids[0]}')")
    if st.get("portal"):
        notes.append(f"{rid} is behind a sign-in page ({st['portal'][:60]}): fc/run.sh net join '{s}'")
    return notes


def placeholder_notes(name: str, venue: dict) -> list[str]:
    """A note per SSID of the venue that contains "TBD" (a placeholder left in venues.json)."""
    return [f"venue {name}: '{s}' is a placeholder SSID; put the real one in config/venues.json"
            for s in venue.get("ssids", []) if "TBD" in s]


def each(robots: list[dict], fn) -> list[tuple[dict, dict]]:
    """fn(robot) for all robots at the same time (one thread each); [(robot, result)] in the order of `robots`."""
    with cf.ThreadPoolExecutor(max_workers=max(1, len(robots))) as ex:
        return list(zip(robots, ex.map(fn, robots)))


def line(r: dict, st: dict) -> str:
    """One printed line for a robot from net.sh's result: reached via which host, ok / FAILED, SSID, address,
    internet, Tailscale, and net.sh's message if any."""
    if not st.get("via"):
        return f"{r['id']}: UNREACHABLE  {st.get('msg', '')}"
    ts = st.get("tailscale") or {}
    online = "online" if st.get("online") else ("SIGN-IN PAGE" if st.get("portal") else "no internet")
    head = f"{r['id']} (via {st['via']}): {'ok' if st.get('ok') else 'FAILED'}"
    body = (f"'{st.get('ssid', '')}' {st.get('addr') or 'no address'} {online}, "
            f"tailscale {'up ' + ts.get('ip', '') if ts.get('up') else 'DOWN'}") if "ssid" in st else ""
    msg = f"  [{st['msg']}]" if st.get("msg") else ""
    return f"{head}  {body}{msg}"


def resolve(robots: list[dict], venues: dict, name: str, run=ssh_run, src=local_source,
            log=lambda s: print(s, file=sys.stderr)) -> list[str]:
    """--udp-host ID=ADDR args (flat list) so the operator never types an address."""
    venue = venue_of(venues, name)
    for n in placeholder_notes(name, venue):
        log(f"fcnet: ! {n}")
    out, ssids = [], set()
    for r, st in each(robots, lambda r: net(r, venues, "status", run=run, timeout=20)):
        addr, how, warn = control_addr(r["id"], st, venue, venues, src)
        log(f"fcnet: {line(r, st)}")
        for n in venue_notes(r["id"], st, name, venue) + ([warn] if warn else []):
            log(f"fcnet:   ! {n}")
        if st.get("ssid"):
            ssids.add(st["ssid"])
        if addr:
            log(f"fcnet:   -> {r['id']} control {addr} ({how})")
            out += ["--udp-host", f"{r['id']}={addr}"]
    if len(ssids) > 1:
        log(f"fcnet: ! robots are on different networks {sorted(ssids)}")
    return out


# what an EAP user / domain / anonymous identity may contain: they go unquoted into the remote command line
EAP_WORD = re.compile(r"[A-Za-z0-9._%+@-]{1,128}")


def add_opts(a) -> tuple[list[str], str]:
    """net.sh add options (each already shell-safe) and the CA PEM text that follows the password on stdin."""
    opts = ([f"--priority {a.priority}"] if a.priority is not None else []) + \
           (["--open"] if a.open else []) + (["--replace"] if a.replace else [])
    eap_only = {"--domain": a.domain, "--ca-cert": a.ca_cert, "--anon": a.anon, "--eap-method": a.eap_method,
                "--phase2": a.phase2, "--no-cert-check": a.no_cert_check or None}
    if not a.eap:
        given = [k for k, v in eap_only.items() if v]
        if given:
            raise SystemExit(f"{', '.join(given)} need --eap USER")
        return opts, ""
    if a.open:
        raise SystemExit("--open and --eap do not go together")
    if a.no_cert_check and (a.domain or a.ca_cert):
        raise SystemExit("--no-cert-check contradicts --domain/--ca-cert")
    if not a.no_cert_check and not a.domain:
        raise SystemExit("--eap needs --domain (e.g. stanford.edu) so a fake hotspot cannot collect the login; "
                         "--no-cert-check skips that check")
    for flag, v in (("--eap", a.eap), ("--domain", a.domain), ("--anon", a.anon)):
        if v and not EAP_WORD.fullmatch(v):
            raise SystemExit(f"bad {flag} {v!r}: letters, digits and . _ % + @ - only")
    pem = ""
    if a.ca_cert:
        try:
            pem = Path(a.ca_cert).read_text()
        except (OSError, UnicodeDecodeError) as e:
            raise SystemExit(f"--ca-cert {a.ca_cert}: {e}") from None
        if "-----BEGIN CERTIFICATE-----" not in pem:
            raise SystemExit(f"--ca-cert {a.ca_cert} is not a PEM certificate (export it as .pem / Base64)")
    opts += [f"--eap {a.eap}"] + [f"{k} {v}" for k, v in (("--domain", a.domain), ("--anon", a.anon),
                                                          ("--eap-method", a.eap_method), ("--phase2", a.phase2)) if v]
    opts += (["--ca-cert -"] if a.ca_cert else []) + (["--no-cert-check"] if a.no_cert_check else [])
    return opts, pem


def main(argv=None, run=ssh_run, ask=getpass.getpass, src=local_source, config: Path = CONFIG) -> int:
    """Parse the command line, run the command on every chosen robot, print one line (or, with --json, one JSON
    object) per robot. Returns 0 when every robot answered ok, else 1; `resolve` prints its arguments and returns 0.
    run / ask / src / config let the tests replace ssh, the password prompt, the route lookup and the config folder."""
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--robots", default=None, help="comma list (default: robots.json entries with a host)")
    common.add_argument("--json", action="store_true", help="print each robot's raw JSON")
    ap = argparse.ArgumentParser(prog="fc/run.sh net", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    P = lambda name: sub.add_parser(name, parents=[common])   # noqa: E731
    P("status").add_argument("venue", nargs="?")
    a_add = P("add")
    a_add.add_argument("ssid")
    a_add.add_argument("--priority", type=int, choices=range(0, 1000), metavar="0-999")
    a_add.add_argument("--open", action="store_true")
    a_add.add_argument("--replace", action="store_true")
    a_add.add_argument("--eap", metavar="USER", help="WPA-Enterprise user, e.g. sunetid@stanford.edu (eduroam)")
    a_add.add_argument("--domain", help="the server certificate's name must end in this (e.g. stanford.edu)")
    a_add.add_argument("--ca-cert", metavar="FILE", help="CA certificate (PEM) on this laptop; default: system CAs")
    a_add.add_argument("--anon", metavar="ID", help="outer (anonymous) identity, e.g. anonymous@stanford.edu")
    a_add.add_argument("--eap-method", choices=["peap", "ttls"])
    a_add.add_argument("--phase2", choices=["mschapv2", "pap", "gtc"])
    a_add.add_argument("--no-cert-check", action="store_true", help="do not check the server (unsafe)")
    P("prefer").add_argument("venue")
    P("up").add_argument("venue")
    P("join").add_argument("ssid")
    P("forget").add_argument("ssid")
    P("radio-on")
    P("resolve").add_argument("venue")
    a = ap.parse_args(argv)

    robots, venues = load(config)
    if a.robots:
        want = a.robots.split(",")
        missing = set(want) - {r["id"] for r in robots}
        if missing:
            raise SystemExit(f"no robots.json entry with a host for {sorted(missing)}")
        robots = [r for r in robots if r["id"] in want]

    if a.cmd == "resolve":
        print("\n".join(resolve(robots, venues, a.venue, run=run, src=src)))
        return 0

    venue = venue_of(venues, a.venue) if getattr(a, "venue", None) else None
    for n in placeholder_notes(a.venue, venue) if venue else []:
        print(f"! {n}")
    q = lambda xs: " ".join(shlex.quote(x) for x in xs)   # noqa: E731
    if a.cmd == "status":
        res = each(robots, lambda r: net(r, venues, "status", run=run))
    elif a.cmd == "radio-on":
        res = each(robots, lambda r: net(r, venues, "radio-on", run=run))
    elif a.cmd == "prefer":
        res = each(robots, lambda r: net(r, venues, "prefer " + q(venue["ssids"]), run=run))
    elif a.cmd == "up":
        print(f"switching to the first network in range of {venue['ssids']} (ssh drops for a few seconds) ...")
        res = each(robots, lambda r: detached(r, venues, "up " + q(venue["ssids"]), run=run))
    elif a.cmd == "forget":   # detached: deleting the network a robot is on drops ssh while it switches
        print(f"deleting the saved '{valid_ssid(a.ssid)}' profile (a robot on it switches networks) ...")
        res = each(robots, lambda r: detached(r, venues, "forget " + q([a.ssid]), run=run))
    elif a.cmd == "join":
        print(f"switching to '{valid_ssid(a.ssid)}' (ssh drops for a few seconds) ...")
        res = each(robots, lambda r: detached(r, venues, "join " + q([a.ssid]), run=run))
    else:  # add
        valid_ssid(a.ssid)
        opts, pem = add_opts(a)
        # the password: asked twice, sent as the first line of each ssh's stdin (the CA PEM after it), then dropped
        psk = ""
        if not a.open:
            psk = ask(f"password for {a.eap} on {a.ssid}: " if a.eap else f"Wi-Fi password for {a.ssid}: ")
            if psk != ask("again: "):
                raise SystemExit("passwords differ; nothing changed")
        res = each(robots, lambda r: net(r, venues, " ".join(["add", q([a.ssid]), *opts]), stdin=psk + "\n" + pem,
                                         run=run))
        psk = ""

    ok = True
    for r, st in res:
        ok &= bool(st.get("ok"))
        print(json.dumps({"robot": r["id"], **st}) if a.json else line(r, st))
        if a.cmd in ("prefer",) and not a.json:
            for c in st.get("changed", []):
                print(f"    {c['id']}: priority {c['from']} -> {c['to']}")
            if st.get("missing"):
                print(f"    not saved on {r['id']}: {st['missing']} (fc/run.sh net add \"SSID\")")
        if a.cmd == "add" and st.get("ok") and not a.json:
            print(f"    saved {st.get('file')} priority {st.get('priority')}"
                  f"{' (in range now)' if st.get('in_range') else ' (not in range here)'}")
            if st.get("cert_check") == "off":
                print("    ! the robot does not check the server: a fake hotspot of this name could collect the login")
            elif st.get("cert_check"):
                print(f"    server check: {st['cert_check']}")
        if venue and a.cmd in ("status", "up") and st.get("via"):
            addr, how, warn = control_addr(r["id"], st, venue, venues, src)
            for n in venue_notes(r["id"], st, a.venue, venue) + ([warn] if warn else []):
                print(f"    ! {n}")
            print(f"    -> control {addr} ({how})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

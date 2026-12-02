"""Buttons first (owner, Dec 1: "I don't like having to use keys unless absolutely necessary"): every action a key
runs on a screen also has a visible button on that screen. Scans the page and kit sources: the keys a page binds
(server ops with a key, minus the groups it skips; its screen-local ops) against its buttons (ops.prompt("K"), a
button that runs the op by name, the STOP ALL / E-STOP ALL pair)."""
import re
from pathlib import Path

import pytest

from fc import ops

UI = Path(__file__).resolve().parents[1] / "ui"
KIT = {p.name: p.read_text() for p in (UI / "kit").glob("*.js")}
# key-only ops that need no button of their own, and why
NO_BUTTON = {
    "goals.switch": "the West / East buttons pick the goal", "goals.wider2": "second key for goals.wider",
    "goals.narrower2": "second key for goals.narrower",
}


def page_ops(src: str) -> dict[str, str]:
    """{op name: key} the page binds."""
    skip = set(re.findall(r'"(\w+)"', (re.search(r"skipGroups:\s*\[([^\]]*)\]", src) or [None, ""])[1]))
    out = {o.name: o.key for o in ops.REGISTRY.values() if o.key and o.group not in skip}
    found = re.findall(r'\.local\(\{\s*name:\s*"([^"]+)"[^}]*?key:\s*"([^"]+)"', src)
    if "fieldKeys(ops)" in src:
        found += re.findall(r'\.local\(\{\s*name:\s*"([^"]+)"[^}]*?key:\s*"([^"]+)"', KIT["pitch.js"])
        assert "name: `goals.${d}`" in KIT["pitch.js"]
        found += [(f"goals.{d}", f"Arrow{d.title()}") for d in ("left", "right", "up", "down")]
    if "getUpOp(ops)" in src:
        found.append(("robot.getup_next", re.search(r'name: "robot.getup_next", label: "[^"]*", key: "(\w)"', KIT["robots.js"])[1]))
    out.update(found)
    return out


def buttons(src: str) -> tuple[set[str], set[str]]:
    """(keys with an ops.prompt button on the page, op names a button on the page or in the kit runs)."""
    keys = set(re.findall(r'ops\.prompt\("([^"]+)"', src))
    code = re.sub(r'name:\s*"[^"]+"', "", src + "".join(KIT.values()))     # registrations are not buttons
    names = set(re.findall(r'"([a-z]+\.[a-z_0-9]+)"', code))
    if re.search(r'data-safety="stop".*?STOP ALL', src) and 'send("Space", { action: "stop" })' in src:
        names.add("stop")
    if re.search(r'data-safety="estop".*?E-STOP ALL', src) and 'send("Esc", { action: "estop", robot: null })' in src:
        names.add("estop")
    return keys, names


def test_every_key_action_has_a_button():
    src = (UI / "play.html").read_text()
    bound = page_ops(src)
    assert {"stop", "estop", "field.lines", "goals.edit", "goals.left", "goals.enter"} <= set(bound)
    keys, names = buttons(src)
    missing = sorted(f"{n} ({k})" for n, k in bound.items()
                     if n not in NO_BUTTON and k not in keys and n not in names)
    assert not missing, f"play.html: key-only actions (add a button): {missing}"


def test_one_operator_screen():
    """Dec 2 (owner): one screen; "/" is the Play screen, the Home screen is gone."""
    assert not (UI / "home.html").exists()
    app = (UI.parent / "app.py").read_text()
    assert 'if path in ("/", "/play", "/home"):' in app and '"play.html"' in app and "home.html" not in app


def test_play_has_the_game_controls_and_the_stop_pair_as_buttons():
    """The game is Start / Pause-Resume / Restart / End (+ who plays), buttons only: no match op on a key."""
    src = (UI / "play.html").read_text()
    keys, names = buttons(src)
    assert {"stop", "estop", "match.play_here", "match.pause", "match.resume", "match.restart", "match.end",
            "match.players"} <= names
    for gone in ("match.kickoff", "show.warmup", "match.reposition", "match.touch", "match.job", "mode.start"):
        assert f'"{gone}"' not in src, f"{gone} is not on the operator screen (it stays on /ops)"
    assert set(page_ops(src)).isdisjoint(o.name for o in ops.REGISTRY.values() if o.group == "match")
    assert '"data-k": "hide"' in src and '"card.hide"' in src           # the final card closes by click
    assert "<details" not in src and "drawer" not in src                 # nothing behind a menu or drawer


def test_only_the_stop_pair_shows_a_key():
    """Space / Esc stay as the backup (hint on those two buttons only); no other key cap on the screen."""
    src = (UI / "play.html").read_text()
    caps = re.findall(r'class="key">([^<]+)<', src) + re.findall(r'class: "key" \}, "([^"]+)"', src)
    assert sorted(caps) == ["Esc", "Space"], caps


def test_operator_text_names_no_gamepad():
    """No gamepad at the demo: the screens never tell the operator to press R3."""
    for p in [*(UI / "kit").glob("*.js"), UI / "play.html"]:
        lines = [ln for ln in p.read_text().splitlines() if "R3" in ln and not ln.lstrip().startswith("//")]
        assert not lines, f"{p.name}: {lines}"
    ctl = (UI.parent / "ctl.py").read_text()      # fc.ctl's failure text too
    assert not [ln for ln in ctl.splitlines() if "R3" in ln and "raise Fail" in ln]

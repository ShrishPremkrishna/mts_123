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
    "menu.up": "the Home menu items are buttons", "menu.down": "the Home menu items are buttons",
    "menu.start": "click a Home menu item (or the slate's START button)",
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


@pytest.mark.parametrize("page", ["home.html", "play.html"])
def test_every_key_action_has_a_button(page):
    src = (UI / page).read_text()
    bound = page_ops(src)
    assert {"stop", "estop", "robot.getup_next", "field.lines", "goals.edit", "goals.left", "goals.enter"} <= set(bound)
    keys, names = buttons(src)
    missing = sorted(f"{n} ({k})" for n, k in bound.items()
                     if n not in NO_BUTTON and k not in keys and n not in names)
    assert not missing, f"{page}: key-only actions (add a button): {missing}"


def test_play_has_the_match_controls_and_the_stop_pair_as_buttons():
    src = (UI / "play.html").read_text()
    keys, names = buttons(src)
    assert {"stop", "estop"} <= names and {"W", "K", "P", "E", "R", "T", "G"} <= keys
    assert 'ops.prompt("T", null, { args: { delta: -1 }' in src          # referee touch -1 has its own button
    assert '"data-k": "close"' in src and '"card.hide"' in src           # the drawer and the end card close by click


def test_home_binds_no_match_keys():
    """Home has no match controls, so K / P / W ... do nothing there (they did, invisibly, before Dec 1)."""
    assert set(page_ops((UI / "home.html").read_text())).isdisjoint(
        o.name for o in ops.REGISTRY.values() if o.group == "match")


def test_operator_text_names_no_gamepad():
    """No gamepad at the demo: the screens never tell the operator to press R3."""
    for p in [*(UI / "kit").glob("*.js"), UI / "home.html", UI / "play.html"]:
        lines = [ln for ln in p.read_text().splitlines() if "R3" in ln and not ln.lstrip().startswith("//")]
        assert not lines, f"{p.name}: {lines}"
    ctl = (UI.parent / "ctl.py").read_text()      # fc.ctl's failure text too
    assert not [ln for ln in ctl.splitlines() if "R3" in ln and "raise Fail" in ln]

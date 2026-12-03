"""The UI kit's dialog rules, run in node with a tiny DOM stand-in (tests/js/ask_test.mjs): Enter presses the focused
button, one question at a time (a second is not asked, never replaces the open one), and a card press that meets an
open question ends instead of sticking. Also there: the Dec 3 operator-screen fixes (no answer from the app, the
PAUSE / RESUME / GO NOW slot, a failed Home's error, the pause panel's line, a ball error, the match-length steps)."""
import shutil
import subprocess
from pathlib import Path

import pytest

NODE = shutil.which("node")


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_ask_dialog_rules_in_node():
    p = subprocess.run([NODE, str(Path(__file__).parent / "js" / "ask_test.mjs")], capture_output=True, text=True, timeout=60)
    assert p.returncode == 0 and p.stdout.strip().endswith("ok"), p.stdout + p.stderr

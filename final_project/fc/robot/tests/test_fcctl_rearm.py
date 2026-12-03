"""fcctl.sh ready / getup: the re-arm lines themselves (step 0's latch archive, step 2's controller list and walker
cycle, _relatch), cut out of fcctl.sh and run with a fake rosq. Any machine with bash: test_fcctl.py runs the whole
command, but only on Linux (flock, setsid, /proc), so on the Mac these lines would otherwise go unrun.

Dec 3 audit: Get up / Ready reported READY on a limp robot (the stock walker stays "active" while e-stopped; only a
deactivate -> activate cycle clears its stop flag) when (i) the cycle's deactivation got no answer, which read as
"legs off", or (ii) it was refused after the latch was already archived, so the next press saw no latch."""
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = open(os.path.join(HERE, "fcctl.sh")).read()
pytestmark = pytest.mark.skipif(not shutil.which("bash"), reason="needs bash")


def cut(start, end, keep_end=True):
    i = SRC.index(start)
    j = SRC.index(end, i)
    return SRC[i:j + (len(end) if keep_end else 0)]


FUNCS = "\n".join([cut("jesc() {", "\n"), cut("_estopped() {", "\n"), cut("_legs() {", "\n"),
                   cut("_relatch() {", "\n}\n")])
STEP0 = cut("    rearm_arch=$FC_LOGS/estop-", "    rearmed=1\n")
STEP2 = cut("  local st sw n=0 tries=${FC_READY_STAND_TRIES:-3}\n",
            "  if [[ \"$st\" == *'\"walker_active\":true'* ]]; then\n", keep_end=False)

HARNESS = r'''
set -uo pipefail
PROFILE_WALKER=w; PROFILE_LEG_CONTROLLERS="w x"
fc_log() { echo "LOG $*"; }
emit() { echo "EMIT $1 $3"; }
ready_fail() { _relatch; echo "FAIL at=$1 exit=$3 $2"; exit "$3"; }   # as the real one: _relatch first (checked below)
_ready_estop_check() { :; }
rosq() {  # LIST_JSON / DEACT_JSON: the answers; NEW_LATCH: an E-STOP lands while the query runs
  echo "$*" >> "$FC_RUN/rosq.log"
  [ -z "${NEW_LATCH:-}" ] || echo '{"reason":"operator_ssh"}' > "$FC_RUN/estop.json"
  if [ "$1" = controllers ]; then printf '%s' "$LIST_JSON"; else printf '%s' "$DEACT_JSON"; fi
}
@FUNCS@
step() {
  local rearmed=0 rearm_arch="" why=link
  if [ -f "$FC_RUN/estop.json" ]; then
@STEP0@
  fi
  [ -z "${NO_ARCHIVE:-}" ] || rm -f "$rearm_arch"   # as after step 0's "|| rm -f": nothing was archived
  [ -z "${FAIL_STEP1:-}" ] || ready_fail profile "running stack has speed cap 0.49, requested 1.5" 1   # a step 1 exit
@STEP2@
  [ -z "${FAIL_LATE:-}" ] || ready_fail stand "nothing moved, press Ready again" 1   # an exit after the legs-off
  echo "CONTINUES $st"
}
step
'''.replace("@FUNCS@", FUNCS).replace("@STEP0@", STEP0).replace("@STEP2@", STEP2)

LATCH = {"reason": "link", "by": "robot", "r3": {"confirmed": False}}
ACTIVE = '{"ok":true,"controllers":{"w":"active","x":"inactive","joint_state_broadcaster":"active"}}'
OFF = '{"ok":true,"controllers":{"w":"inactive","x":"inactive","joint_state_broadcaster":"active"}}'
NO_ANSWER = '{"ok":false,"error":"controller_manager not reachable (no answer within 10 s)"}'


@pytest.fixture
def step(tmp_path):
    run, logs = tmp_path / "run", tmp_path / "logs"
    run.mkdir()
    logs.mkdir()
    (tmp_path / "harness.sh").write_text(HARNESS)

    def go(latched=True, list_json=ACTIVE, deact_json=OFF, **env):
        if latched:
            (run / "estop.json").write_text(json.dumps(LATCH))
            (run / "estop.json").chmod(0o600)
        e = {**os.environ, "PATH": os.path.dirname(sys.executable) + os.pathsep + os.environ["PATH"], "HERE": HERE,
             "FC_RUN": str(run), "FC_LOGS": str(logs), "FC_READY_STAND_TRIES": "1", "LIST_JSON": list_json,
             "DEACT_JSON": deact_json, **env}
        out = subprocess.run(["bash", str(tmp_path / "harness.sh")], env=e, capture_output=True, text=True, timeout=60)
        log = (run / "rosq.log").read_text().splitlines() if (run / "rosq.log").exists() else []
        return out.returncode, out.stdout + out.stderr, log

    go.latch = run / "estop.json"
    go.archives = lambda: sorted(logs.glob("estop-*.json"))
    return go


def relatched(step):
    return (json.loads(step.latch.read_text()) == LATCH and step.archives() == []
            and step.latch.stat().st_mode & 0o777 == 0o600)


def test_the_layout_this_file_cuts_from_is_still_there():
    assert "ready_fail rearm" in STEP2 and "ready_fail stand" in STEP2 and STEP2.rstrip().endswith("put back from here")
    real = cut("ready_fail() {", "\n}\n").splitlines()
    assert real[1].strip() == "_relatch" and real[2].strip().startswith("emit error")   # every failed Ready re-latches
    assert STEP0.count("\n") == 3 and "rearm_arch" in FUNCS


def test_normal_estop_the_bridge_switched_the_legs_off_no_cycle_no_latch(step):
    """Unchanged path: one controller list, no deactivation, on to the stand request with the latch archived."""
    rc, out, log = step(list_json=OFF)
    assert rc == 0 and "CONTINUES" in out and '"walker_active":false' in out and "FAIL" not in out, out
    assert log == ["controllers"]
    assert not step.latch.exists() and len(step.archives()) == 1
    assert json.loads(step.archives()[0].read_text()) == LATCH


def test_walker_reading_active_is_cycled_on_a_real_answer(step):
    rc, out, log = step()
    assert rc == 0 and "CONTINUES" in out and "FAIL" not in out and "put back" not in out, out
    assert log == ["controllers", "switch  w x"]
    assert not step.latch.exists() and len(step.archives()) == 1


@pytest.mark.parametrize("answer", [
    NO_ANSWER,                                              # rosq.py: its first list got no answer
    '{"ok":true,"deactivate":["w"],"controllers":null}',    # rosq.py: switched, the list after it got no answer
    "",                                                     # rosq killed by its timeout: no output at all
])
def test_an_unanswered_deactivation_is_not_legs_off_and_the_latch_goes_back(step, answer):
    """(i): readiness.legs(None) says "active_legs":[] with "reachable":false; that used to pass as legs off."""
    rc, out, log = step(deact_json=answer)
    assert rc == 1 and "FAIL at=rearm exit=1" in out and "still E-STOPPED" in out and "CONTINUES" not in out, out
    assert log == ["controllers", "switch  w x"]
    assert relatched(step) and "e-stop latch (link) put back" in out, out


def test_a_refused_deactivation_puts_the_latch_back(step):
    """(ii): the failure used to leave no latch, so the next press took the limp walker for "already standing"."""
    rc, out, _ = step(deact_json='{"ok":false,"error":"switch_controller answered ok=false","controllers":'
                                 '{"w":"active","x":"inactive"}}')
    assert rc == 1 and "FAIL at=rearm exit=1" in out and "CONTINUES" not in out, out
    assert relatched(step)
    rc, out, log = step(latched=False)                     # the next press: latched again, so it cycles the walker
    assert rc == 0 and "CONTINUES" in out and log[-2:] == ["controllers", "switch  w x"], out
    assert not step.latch.exists() and len(step.archives()) == 1


def test_no_controller_list_on_a_rearm_puts_the_latch_back_and_without_a_latch_changes_nothing(step):
    rc, out, log = step(list_json='{"mux":{"ok":true},"controllers":null}')
    assert rc == 1 and "FAIL at=stand exit=1 controller manager not answering after 1 tries" in out, out
    assert relatched(step) and log == ["controllers"]
    step.latch.unlink()
    rc, out, _ = step(latched=False, list_json='{"mux":{"ok":true},"controllers":null}')   # a Ready with no latch
    assert rc == 1 and "FAIL at=stand exit=1" in out and "put back" not in out, out
    assert not step.latch.exists() and step.archives() == []


def test_without_an_archive_a_latch_is_written_anyway(step):
    rc, out, _ = step(deact_json=NO_ANSWER, NO_ARCHIVE="1")
    assert rc == 1 and "FAIL at=rearm" in out, out
    latch = json.loads(step.latch.read_text())
    assert latch == {"reason": "link", "by": "fcctl ready: re-arm not finished"}
    assert step.latch.stat().st_mode & 0o777 == 0o600 and step.archives() == []


def test_a_newer_latch_is_never_overwritten(step):
    rc, out, _ = step(list_json="", NEW_LATCH="1")
    assert rc == 1 and "FAIL at=stand" in out and "put back" not in out, out
    assert json.loads(step.latch.read_text()) == {"reason": "operator_ssh"}
    assert len(step.archives()) == 1 and json.loads(step.archives()[0].read_text()) == LATCH


def test_a_failure_between_the_archive_and_the_legs_off_keeps_the_robot_e_stopped(step):
    """Dec 3 review: step 1's exits (a stack option mismatch, a start that never got READY) ran after the latch was
    archived and left none; the next press then took the limp walker for standing. ready_fail puts it back."""
    rc, out, log = step(FAIL_STEP1="1")
    assert rc == 1 and "FAIL at=profile" in out and log == [], out
    assert relatched(step) and "e-stop latch (link) put back" in out, out


def test_a_failure_after_the_legs_are_confirmed_off_leaves_no_latch(step):
    """From there the robot is an ordinary lying robot (controllers inactive): the next Ready stands it, no cycle."""
    rc, out, log = step(FAIL_LATE="1")
    assert rc == 1 and "FAIL at=stand" in out and "put back" not in out, out
    assert log == ["controllers", "switch  w x"] and not step.latch.exists() and len(step.archives()) == 1

"""fcctl.sh deadlines run on the monotonic clock (no ROS, no robot; runs on the Mac too).

Dec 2 red: the Pi has no RTC, NTP stepped the wall clock +24 min during a start, bash's $SECONDS followed it and the
100 s homing deadline in profiles/stock.sh expired at once (healthy stack marked FAILED). fc_mono / _now read
/proc/uptime instead."""
import glob
import os
import re
import subprocess

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FCCTL = os.path.join(HERE, "fcctl.sh")
CLOCK_START = "# ---------------------------------------------------------------- monotonic clock"


def clock_section(text):
    start = text.index(CLOCK_START)
    end = text.index("\n# ----", start + len(CLOCK_START))
    return text[start:end]


def run_clock(uptime_path, expr):
    snippet = clock_section(open(FCCTL).read()).replace("/proc/uptime", str(uptime_path))
    out = subprocess.run(["bash", "-c", snippet + "\n" + expr], capture_output=True, text=True, timeout=10)
    assert out.returncode == 0, out.stderr
    return out


def test_helpers_read_uptime(tmp_path):
    up = tmp_path / "uptime"
    up.write_text("12345.67 45678.90\n")
    out = run_clock(up, 'echo "$(fc_mono) $(_now)"')
    assert out.stdout.split() == ["12345", "12345.67"]
    assert out.stderr == ""


def test_helpers_fall_back_without_proc_uptime(tmp_path):
    out = run_clock(tmp_path / "missing", 'echo "$(fc_mono)"; _now')
    lines = out.stdout.split()
    assert re.fullmatch(r"\d+", lines[0]) and re.fullmatch(r"\d+[.,]?\d*\S*", lines[1])
    assert out.stderr == ""


def test_no_wall_clock_in_deadline_code():
    """Outside the clock helpers' own fallback, no code line in fcctl.sh or a profile reads $SECONDS / EPOCHREALTIME."""
    sources = {FCCTL: open(FCCTL).read().replace(clock_section(open(FCCTL).read()), "")}
    for p in glob.glob(os.path.join(HERE, "profiles", "*.sh")):
        sources[p] = open(p).read()
    bad = []
    for path, text in sources.items():
        for n, line in enumerate(text.splitlines(), 1):
            if not line.lstrip().startswith("#") and re.search(r"\bSECONDS\b|EPOCHREALTIME|EPOCHSECONDS", line):
                bad.append(f"{os.path.basename(path)}:{n}: {line.strip()}")
    assert not bad, "wall-clock deadlines (use fc_mono / _now):\n" + "\n".join(bad)

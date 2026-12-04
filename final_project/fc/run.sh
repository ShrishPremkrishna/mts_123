#!/usr/bin/env bash
# Pupper FC laptop app launcher: uses <repo>/.venv-fc (made from fc/requirements.txt if missing).
#
#   fc/run.sh                         # sim: the operator screen http://127.0.0.1:8800/, test bench /ops
#   fc/run.sh camera --robots blue --udp-host blue=10.19.203.20
#   fc/run.sh camera                  # asks each robot its address (venue "auto"; --venue NAME adds Wi-Fi checks)
#   fc/run.sh camera --lens main      # phone on its 1x lens (default: 0.5x ultra-wide; RUNBOOK "Camera lens")
#   fc/run.sh net status coda         # robots' Wi-Fi over ssh (fc/tools/fcnet.py; RUNBOOK "Network")
#   fc/run.sh camera --video synthetic --no-link --dry-run-ops    # offline rehearsal
#
# Extra arguments go to `python -m fc.app`. FC_PYTHON=/path/to/python3.12 picks the base interpreter.
set -euo pipefail
# Paths. REPO is the main checkout even when this script runs from a git worktree (--git-common-dir is the main
# checkout's .git), so every worktree uses the one venv.
FC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT="$(dirname "$FC_DIR")"                       # final_project/
REPO="$(git -C "$PROJECT" rev-parse --path-format=absolute --git-common-dir 2>/dev/null | sed 's#/\.git$##')"
[ -n "$REPO" ] || REPO="$(dirname "$PROJECT")"
VENV="${FC_VENV:-$REPO/.venv-fc}"                    # shared by every worktree of this repo
REQ="$FC_DIR/requirements.txt"

# First run: make the venv. The packages are installed by the check below.
if [ ! -x "$VENV/bin/python" ]; then
  base="${FC_PYTHON:-$(command -v python3.12 || true)}"
  [ -n "$base" ] || { echo "Python 3.12 not found: brew install python@3.12, or set FC_PYTHON=/path/to/python3.12" >&2; exit 1; }
  echo "creating $VENV with $base" >&2
  "$base" -m venv "$VENV"
fi
# install/repair when a pinned package is missing or at another version. A line may carry a platform marker
# (`pkg==1.0; sys_platform == "darwin"`): skipped on other platforms. A failed install (offline) warns and starts
# with what is installed: a missing package then fails at import with its own name.
if ! "$VENV/bin/python" - "$REQ" <<'PY'
import importlib.metadata as m, re, sys
for line in open(sys.argv[1]):
    spec, _, marker = line.split("#")[0].partition(";")
    plat = re.search(r"""sys_platform\s*==\s*["']([^"']+)["']""", marker)
    if "==" not in spec or (plat and plat.group(1) != sys.platform):
        continue
    name, ver = (s.strip() for s in spec.split("==", 1))
    try:
        assert m.version(name) == ver
    except Exception:
        sys.exit(1)
PY
then
  echo "installing $REQ into $VENV" >&2
  "$VENV/bin/python" -m pip install --disable-pip-version-check -q -r "$REQ" ||
    echo "fc/run.sh: WARNING: pip install failed (offline?); starting with the installed packages" >&2
fi

# `python -m fc...` finds the fc package from final_project/.
cd "$PROJECT"
# `fc/run.sh net ...` is the robots' Wi-Fi tool, not the app: hand over to it and stop here.
[ "${1:-}" = net ] && { shift; exec "$VENV/bin/python" -m fc.tools.fcnet "$@"; }
# First word sim | camera picks the world source (none = sim); everything after it goes to the app.
source="sim"
case "${1:-}" in
  sim|camera) source="$1"; shift ;;
esac
# --venue NAME: resolve each robot's control address now (fcnet resolve) and pass it as --udp-host; any --udp-host
# given by hand comes later and wins. Not an app flag, so it is taken out here.
# --robots goes on to the app and is also remembered here, so the address lookup asks only those robots.
venue="" robots="" args=()
while [ $# -gt 0 ]; do
  case "$1" in
    --venue) venue=${2:?--venue needs a name (config/venues.json)}; shift 2 ;;
    --venue=*) venue=${1#--venue=}; shift ;;
    --robots) robots=${2:-}; args+=("$1" "${2:-}"); shift 2 ;;
    --robots=*) robots=${1#--robots=}; args+=("$1"); shift ;;
    *) args+=("$1"); shift ;;
  esac
done
udp=() auto=""
# camera with no --venue / --udp-host: resolve anyway (venue "auto": LAN address when the laptop shares the robot's
# subnet, else Tailscale), so a plain `fc/run.sh camera` works at any venue; a failed lookup starts the app as before.
case " ${args[*]-} " in *" --udp-host"*|*" --no-link "*|*" --video"*) ;; *)
  [ "$source" = camera ] && [ -z "$venue" ] && venue=auto auto=1 ;; esac
# The automatic lookup is also skipped with --no-link (nothing is sent) or --video (a recorded or synthetic picture).
# fcnet resolve prints the arguments one per line on stdout (--udp-host, ID=ADDR, ...; its notes go to stderr).
# A lookup asked for with --venue must work (else exit 1); the automatic one only warns.
if [ -n "$venue" ]; then
  if resolved=$("$VENV/bin/python" -m fc.tools.fcnet resolve "$venue" ${robots:+--robots "$robots"}); then
    while IFS= read -r l; do [ -n "$l" ] && udp+=("$l"); done <<< "$resolved"
  elif [ -z "$auto" ]; then
    exit 1
  else
    echo "fc/run.sh: robot address lookup failed; starting with config/robots.json addresses" >&2
  fi
fi
# camera (a match): keep the Mac awake (display, idle, system, disk) while the app runs; -w follows this pid,
# which the exec below hands to the app.
[ "$source" = camera ] && command -v caffeinate >/dev/null && { caffeinate -dims -w $$ & }
# ${a[@]+"${a[@]}"}: an empty array expands to nothing instead of an "unbound variable" error (set -u, macOS bash 3.2).
exec "$VENV/bin/python" -m fc.app --source "$source" ${udp[@]+"${udp[@]}"} ${args[@]+"${args[@]}"}

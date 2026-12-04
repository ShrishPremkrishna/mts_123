#!/usr/bin/env bash
# Read-only: compare final_project/fc/robot (working tree) with <host>:~/fc-v1/robot. No output + "MATCH" = identical.
# usage: bash sha_check.sh [host]   (run after fc/robot/stage.sh <host>)
# Runs on the laptop; its one ssh only lists and hashes. Left out on both sides: provision/ and sim/ (not staged),
# caches, and the per-robot files link.key, robot_id and imu_params.json (so the key is never hashed or printed).
# Diff lines: `<` laptop, `>` robot. Exit 0 with MATCH only when every compared file hashes the same; anything
# else, including an unreachable host (every file then shows as missing on the robot), prints no MATCH.
set -euo pipefail
host=${1:-mts}
cd "$(dirname "${BASH_SOURCE[0]}")"   # final_project/fc/robot, wherever the repo is cloned
F="-type f ! -path './provision/*' ! -path './sim/*' ! -name '*.pyc' ! -path '*/__pycache__/*' ! -path './.pytest_cache/*' ! -name link.key ! -name robot_id ! -name imu_params.json"
diff <(eval find . $F | LC_ALL=C sort | xargs shasum -a 256) \
     <(ssh -o BatchMode=yes -o ConnectTimeout=8 "$host" "cd ~/fc-v1/robot && find . $F | LC_ALL=C sort | xargs sha256sum") && echo "MATCH (files checked: $(eval find . $F | wc -l | tr -d ' '))"

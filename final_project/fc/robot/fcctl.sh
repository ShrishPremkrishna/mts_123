#!/usr/bin/env bash
# fcctl.sh — Pupper FC robot control. Runs ON the Pi from ~/fc-v1/robot/.
#   status                      one JSON line (incl. "phase": off|starting|homed|standing|ready|fault, "light")
#   ready [profile] [--confirm [--stand-now]] [--no-home] [--no-bridge] [--skip-imu-check] [STACK OPTIONS]
#                               homed -> playing: wait READY, stand the walker in software (or wait for the
#                               gamepad), start the bridge. Not running: homes (needs --confirm) and stops
#                               at "homed" (move it to the floor, run ready again) unless --stand-now.
#                               --no-home (the UI's Ready): never starts the stack; not running -> refused
#                               (exit 7, "at":"not_homed": put it on the stand and press Home), nothing moves.
#                               E-stopped (run/estop.json): --confirm re-arms (clears the latch, restands).
#                               Progress as JSON lines on stdout; the last one has "done":true.
#   getup                       a fallen / e-stopped robot back to playing WITHOUT homing (the UI's Get up): stack
#                               must be running (else "needs Ready with homing (on the stand)"). Tilt gate (IMU
#                               upright within FC_UPRIGHT_MAX_DEG, default 25), re-arm, stand, bridge = ready --confirm
#                               on the running stack. Stays down (refuses, nothing moves) on an IMU-fault latch
#                               (imu_*: use Ready after checking the IMU) or when the robot is not upright.
#                               ready also runs the tilt gate before any stand (exit 6 "upright").
#   down [--keep-stack] [--force]
#                               park the bridge (zero only; link E-STOP still armed), lie down (stock: lowered
#                               under position control by the lie-down controller, aborted by a link E-STOP /
#                               fallen cutoff / R3; otherwise a damped drop like R3), bridge stop, confirm no
#                               leg controller active, stop the stack; JSON lines. Not confirmed: abort,
#                               stack left running, exit 1 (--force = UNSAFE: stops a possibly standing robot)
#   estop                       operator E-STOP that needs no bridge and no gamepad (the app runs it over ssh when
#                               no bridge acks or a Home/Ready/Get up is in flight): latch run/estop.json, kill a
#                               running ready/getup; a running bridge -> SIGUSR2 (its R3 action); homing -> stop
#                               the stack (legs limp); else rosq: /emergency_stop + leg controllers off, confirmed
#                               (= the link E-STOP). No lock, idempotent, one JSON line
#   boot                        run by fc-boot.service at power-on (boot/README.md); never by hand
#   start <profile> --confirm [STACK OPTIONS]
#                               start a robot stack (HOMES THE LEGS: robot on the stand)
#   STACK OPTIONS (SPEC v1.1)   --speed-cap <0.30..1.50> (walker max_vx_forward/speed_cap; default 0.49)
#                               --back-cap <0.30..0.60> (walker max_vx_backward; default 0.3; <= the speed cap)
#                               --heading-hold on|off (default on). Built into one verified per-start
#                               overlay (stack_overlay.py) under the run dir; *_hh0 profiles = --heading-hold off.
#                               --lean on|off (stock; default on: foxglove_bridge and the onboard camera node
#                               are not launched, less Pi heat) --camera on|off (with lean: keep the camera
#                               node; default off). The walking path (controllers, joy, estop) is unchanged.
#                               --kick on|off (stock; default off): also load the inactive leg-kick controller
#                               (the student slot runs it); the bridge then accepts signed kick requests
#   stop [--force]              stop what fcctl started (bridge, walker, stack) and only that; refuses
#                               (stack left running) if a leg controller cannot be confirmed inactive
#   bridge start [--profile P] [--robot-id ID] [--allow-from IP[,IP]] [--reset-replay]
#                [--no-imu-stop] [--no-mux-guard] | bridge stop
#                               (robot id defaults to ~/fc-v1/robot/robot_id, written by stage.sh;
#                                key: ~/fc-v1/robot/link.key, 0600; replay state: run/bridge_state.json)
#   cam start [--width W] [--fps F] [--quality Q] | cam stop
#                               optional robot-POV feed: camstream.py, MJPEG on :8090 (robots.json cam_url).
#                               Off unless started; default 160x120 @ 5 fps (~1.3% of one core, ~0.13 Mbit/s,
#                               README). Running stack's camera node if launched (read-only ROS), else
#                               picamera2 at the stream rate. stop (and down when it stops the stack) ends it
#   battery                     one JSON line {"ok":true,"battery":{"pct":N,"volts":V}} from the stock
#                               check_batt_voltage.py (FC_BATTERY_SCRIPT, default ~/pupperv3-monorepo/robot/utils/).
#                               Reads the ADC on the shared I2C-1 bus: on demand only (the UI's Battery button)
#   imu-test <seconds>          delegates to imu_test.py (IMU lane) if present
#   i2c-recover [--check] [--force]
#                               free a hung I2C-1 bus (BNO "SDA stuck at low") without a power cycle:
#                               imu/i2c_recover.sh (9+ SCL pulses, controller unbind/bind; one JSON line).
#                               Refuses while a robot stack runs unless --force; --check only reads levels
#   imu-level [--seconds S] [--dry-run] [--legs-on] | imu-level check|show
#                               BNO accel calibration (fc/notes/rca-20261127-tilt.md): robot sitting LEVEL on the
#                               stand, legs off, stack running. Captures the published IMU (read-only), refuses on
#                               motion/noise, saves run/imu_cal.json (survives stage.sh); the v4 driver applies it
#                               at the next stack start. check = tilt at rest now; show = stored vs applied
#   walk | rest                 activate / deactivate the profile's walker controller (optional;
#                               the gamepad X / R3 do the same)
# Profiles: profiles/<name>.sh (*_hh0 = alias: same stack with --heading-hold off). State: ~/fc-v1/run/ (pidfiles, active,
# estop.json latch), runs: ~/fc-v1/runs/ (stack.json = the start's options/overlay record).
# Never touches systemd units. Never SIGKILLs a robot stack (estop SIGKILLs only a ready/getup command tree).
#
# (Lines 2-67 are printed as the usage text by the last line of this file: add notes below them, not inside.)
# Who runs it: the laptop app over ssh (fc/app.py: status, ready, getup, down, start, stop, bridge start|stop,
# imu-test, estop, cam start, battery), fc-boot.service at power-on (boot, if installed), and the operator by hand.
# What it changes on the Pi:
#   processes   the stack launch, teleop, cmd_vel_mux (profiles/<name>.sh), the bridge and the POV feed, each a
#               detached session with a pidfile in run/ (fc_spawn); stopped with SIGINT (the starter: SIGTERM), then
#               one SIGTERM, never SIGKILL
#   motion      start = the stack homes the legs. ready / getup / walk = a leg controller is activated (the robot
#               stands). down / stop = leg controllers deactivated, lowered first when the lie-down controller is
#               loaded, else a damped drop; rest / estop = deactivated at once (damped drop). All of it is requests
#               to the stock controller manager through rosq.py (estop: through the live bridge when there is one);
#               fcctl sends no joint command itself.
#   files       fcctl's own writes stay under ~/fc-v1 (FC_ROOT): run/ (pidfiles, active, locks, estop.json,
#               boot.json), runs/<UTC>-<profile>/ (logs, READY | FAILED, stack.json, overlay/), logs/ (bridge.log,
#               ready.log, archived latches)
#   system      Wi-Fi power save off (sudo -n iw, in ready) and the touchscreen driver bind (touch.sh, sudo -n)
# Locks: run/lock (fd 9; start, stop, bridge start, cam start, i2c-recover) and run/ready.lock (fd 8; ready, getup,
# down). Both are non-blocking: a second command is refused, not queued. estop takes neither, so it always runs.
# E-stop latch run/estop.json: written by the bridge (drive_bridge.py, every latch reason) and by `estop`; read by
# ready, getup, down, stop, status and bridge start; removed only by ready / getup --confirm (step 0 of cmd_ready,
# which archives it to logs/) and put back by _relatch if that re-arm fails early.
# Output: JSON on stdout (one line; one line per step for ready / getup / down), log text on stderr. imu-test passes
# imu_test.py's output through.
set -uo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FC_ROOT=${FC_ROOT:-$HOME/fc-v1}
FC_RUN=$FC_ROOT/run
FC_RUNS=$FC_ROOT/runs
FC_LOGS=$FC_ROOT/logs
mkdir -p "$FC_RUN" "$FC_RUNS" "$FC_LOGS"
chmod 700 "$FC_ROOT" "$FC_RUN" "$FC_RUNS" 2>/dev/null || true

# fc_log : stderr only, so stdout stays machine-readable. die : log, one {"ok":false,"error":...} line, exit 1
# (double quotes in the message become single quotes; ready / getup / down use ready_fail instead).
fc_log() { echo "[fcctl $(date +%H:%M:%S)] $*" >&2; }
die() { fc_log "$*"; printf '{"ok":false,"error":"%s"}\n' "${*//\"/\'}"; exit 1; }

# ---------------------------------------------------------------- monotonic clock
# Every timeout, deadline and heartbeat reads seconds since boot (/proc/uptime), never the wall clock. The Pi
# has no RTC: timesyncd restores the last saved time at boot and NTP steps it later, and bash's $SECONDS and
# $EPOCHREALTIME follow the step (Dec 2 red: +24 min during a start, the 100 s homing deadline expired at once
# and a healthy stack was marked FAILED). Profiles (sourced) use these too. Off Linux (no /proc/uptime) they
# fall back to $SECONDS / the wall clock.
fc_mono() {  # whole seconds, monotonic
  local u
  if read -r u _ 2> /dev/null < /proc/uptime; then echo "${u%%.*}"; else echo "$SECONDS"; fi
}
_now() {  # fractional seconds (1/100 s), monotonic: only ever differenced
  local u
  if read -r u _ 2> /dev/null < /proc/uptime; then echo "$u"
  elif [ -n "${EPOCHREALTIME:-}" ]; then echo "${EPOCHREALTIME/,/.}"
  else date +%s.%N; fi
}

# ---------------------------------------------------------------- Wi-Fi power save
# Dec 2: power save was on on both robots (Pi -> router 187 / 323 ms average, ~1 s peaks) and dropped the 1.0 s link.
# status reports it, ready turns it off; provision --apply-os (os_items.sh wifi_ps) makes it permanent. iw lives in
# /usr/sbin, outside a login user's PATH; reading needs no root.
FC_IW=${FC_IW:-$(command -v iw 2> /dev/null || echo /usr/sbin/iw)}
FC_WIFI_IFACE=${FC_WIFI_IFACE:-wlan0}
fc_wifi_ps() {  # on|off|unknown (no iw, no such interface, unexpected output)
  local out
  out=$(timeout 3 "$FC_IW" dev "$FC_WIFI_IFACE" get power_save 2> /dev/null) || { echo unknown; return 0; }
  case "$out" in *"Power save: on"*) echo on ;; *"Power save: off"*) echo off ;; *) echo unknown ;; esac
}
# fc_wifi_ps_off : turn power save off if it is on (sudo -n, as touch.sh). Never fails: logs what it found and did.
fc_wifi_ps_off() {
  [ "$(fc_wifi_ps)" = on ] || return 0
  if timeout 3 ${FC_SUDO:-sudo -n} "$FC_IW" dev "$FC_WIFI_IFACE" set power_save off 2> /dev/null && [ "$(fc_wifi_ps)" = off ]; then
    fc_log "wifi power save was ON ($FC_WIFI_IFACE): turned off (until a reboot or reconnect; provision --apply-os keeps it off)"
  else
    fc_log "WARNING: wifi power save is ON ($FC_WIFI_IFACE) and could not be turned off (sudo -n?): expect link drops"
  fi
  return 0
}

# ---------------------------------------------------------------- process helpers
# A pidfile holds "pid starttime" (field 22 of /proc/PID/stat, the start time in clock ticks since boot). A role
# counts as alive only if both still match, so a pid reused by another process is never signalled.
_starttime() { awk '{print $22}' "/proc/$1/stat" 2>/dev/null; }

# fc_spawn ROLE LOG CMD... : detached session leader; pidfile holds "pid starttime".
# 9>&- 8>&- : the child must not inherit the fcctl lock (fd 9) or the ready lock (fd 8), or every later
# stop/bridge start/ready is refused.
fc_spawn() {
  local role=$1 log=$2; shift 2
  local pidfile=$FC_RUN/$role.pid
  rm -f "$pidfile"
  # bash -c (not a background job) so the child keeps default SIGINT handling.
  setsid -f bash -c 'echo $$ > "$1.tmp"; shift; exec "$@"' fc_spawn "$pidfile" "$@" >> "$log" 2>&1 < /dev/null 9>&- 8>&-
  local i pid
  # The child writes its own pid to ROLE.pid.tmp; wait up to 2 s (40 x 0.05) for it, then record pid + start time.
  # No pid in time returns 1, although the child may still come up (fc_adopt_orphans picks that case up in stop).
  for i in $(seq 40); do
    if [ -s "$pidfile.tmp" ]; then
      pid=$(cat "$pidfile.tmp"); echo "$pid $(_starttime "$pid")" > "$pidfile"; rm -f "$pidfile.tmp"
      return 0
    fi
    sleep 0.05
  done
  fc_log "spawn $role: no pid"; return 1
}

fc_pid() {  # prints pid if ROLE's recorded process is still the same process
  local pidfile=$FC_RUN/$1.pid pid st
  [ -f "$pidfile" ] || return 1
  read -r pid st < "$pidfile" || return 1
  [ -n "${pid:-}" ] && [ -d "/proc/$pid" ] && [ "$(_starttime "$pid")" = "${st:-x}" ] || return 1
  echo "$pid"
}
fc_alive() { fc_pid "$1" > /dev/null; }

# A starter killed between setsid and writing the pidfile leaves only ROLE.pid.tmp: adopt those.
fc_adopt_orphans() {
  local f pid role
  for f in "$FC_RUN"/*.pid.tmp; do
    [ -f "$f" ] || continue
    role=$(basename "$f" .pid.tmp); pid=$(cat "$f" 2>/dev/null)
    if [[ "$pid" =~ ^[0-9]+$ ]] && [ -d "/proc/$pid" ] && [ ! -f "$FC_RUN/$role.pid" ]; then
      echo "$pid $(_starttime "$pid")" > "$FC_RUN/$role.pid"; fc_log "adopted $role (pid $pid)"
    fi
    rm -f "$f"
  done
}

# fc_signal_group ROLE SIG TIMEOUT : signal ROLE's process group, wait, escalate once to TERM.
# Waits TIMEOUT s after SIG, then 5 s after TERM. 0 = gone (or was not running; the pidfile is removed);
# 1 = still running after both: left alone on purpose (no SIGKILL), the caller reports it.
fc_signal_group() {
  local role=$1 sig=$2 timeout=$3 pid
  pid=$(fc_pid "$role") || { rm -f "$FC_RUN/$role.pid"; return 0; }
  for s in "$sig" TERM; do
    kill "-$s" -- "-$pid" 2>/dev/null || kill "-$s" "$pid" 2>/dev/null
    local end=$(($(fc_mono) + timeout))
    while [ "$(fc_mono)" -lt "$end" ]; do
      fc_alive "$role" || { rm -f "$FC_RUN/$role.pid"; return 0; }
      sleep 0.2
    done
    timeout=5
  done
  fc_log "$role (pid $pid) did not exit; left running for manual inspection"
  return 1
}

# load_profile NAME : source profiles/NAME.sh into this shell (dies on an unknown name). A profile defines PROFILE_*
# (walker, leg controller list, topics, options) and four functions: profile_env (ROS environment), profile_start
# RUN (launch and wait until homed), profile_alive RUN, profile_stop RUN. Nothing is started by loading it.
load_profile() {
  local name=$1
  [[ "$name" =~ ^[a-z0-9_]+$ ]] && [ -f "$HERE/profiles/$name.sh" ] || die "unknown profile '$name' (have: $(cd "$HERE/profiles" && ls *.sh | sed 's/\.sh$//' | tr '\n' ' '))"
  PROFILE=$name
  # The profile file decides the default heading hold (an alias sets FC_HEADING_HOLD=0 and sources its base).
  unset FC_HEADING_HOLD PROFILE_HEADING_HOLD PROFILE_LIEDOWN PROFILE_LEAN PROFILE_CAMERA PROFILE_KICK
  # shellcheck disable=SC1090
  source "$HERE/profiles/$name.sh"
  case "${PROFILE_HEADING_HOLD:-}" in on|off|"") ;; *) die "profile '$name': bad heading hold '$PROFILE_HEADING_HOLD' (FC_HEADING_HOLD must be 0 or 1)" ;; esac
  PROFILE_HH_ALIAS=${FC_HEADING_HOLD+set}   # the profile itself fixed the heading hold (stock_hh0)
}

# ---------------------------------------------------------------- stack options (SPEC v1.1)
# STACK_SPEED_CAP ("" = profile default 0.49) and STACK_HH ("" = profile default) come from --speed-cap /
# --heading-hold; the detached starter receives them as FC_STACK_SPEED_CAP / FC_STACK_HEADING_HOLD.
STACK_SPEED_CAP=${FC_STACK_SPEED_CAP:-}
STACK_BACK_CAP=${FC_STACK_BACK_CAP:-}   # "" = stock 0.3; --back-cap (walker-backward.md ladder)
STACK_HH=${FC_STACK_HEADING_HOLD:-}
STACK_LEAN=${FC_STACK_LEAN:-}       # "" = profile default (stock: on); --lean
STACK_CAMERA=${FC_STACK_CAMERA:-}   # "" = profile default (stock: off); --camera
STACK_KICK=${FC_STACK_KICK:-}       # "" = off; --kick on loads the leg-kick controller (stock only)
STACK_ERR=""
# stack_opt OPTION VALUE : 0 = consumed (sets STACK_*), 1 = invalid (STACK_ERR says why)
stack_opt() {
  case "$1" in
    --speed-cap)
      [[ "${2:-}" =~ ^[0-9]*[.]?[0-9]+$ ]] && awk -v v="$2" 'BEGIN { exit !(v >= 0.30 && v <= 1.50) }' ||
        { STACK_ERR="--speed-cap needs a number in 0.30..1.50 (got '${2:-}')"; return 1; }
      STACK_SPEED_CAP=$2 ;;
    --back-cap)
      [[ "${2:-}" =~ ^[0-9]*[.]?[0-9]+$ ]] && awk -v v="$2" 'BEGIN { exit !(v >= 0.30 && v <= 0.60) }' ||
        { STACK_ERR="--back-cap needs a number in 0.30..0.60 (got '${2:-}')"; return 1; }
      STACK_BACK_CAP=$2 ;;
    --heading-hold)
      [[ "${2:-}" =~ ^(on|off)$ ]] || { STACK_ERR="--heading-hold needs on|off (got '${2:-}')"; return 1; }
      STACK_HH=$2 ;;
    --lean)
      [[ "${2:-}" =~ ^(on|off)$ ]] || { STACK_ERR="--lean needs on|off (got '${2:-}')"; return 1; }
      STACK_LEAN=$2 ;;
    --camera)
      [[ "${2:-}" =~ ^(on|off)$ ]] || { STACK_ERR="--camera needs on|off (got '${2:-}')"; return 1; }
      STACK_CAMERA=$2 ;;
    --kick)
      [[ "${2:-}" =~ ^(on|off)$ ]] || { STACK_ERR="--kick needs on|off (got '${2:-}')"; return 1; }
      STACK_KICK=$2 ;;
    *) STACK_ERR="unknown stack option '$1'"; return 1 ;;
  esac
}
# apply_stack_opts : after load_profile. Refuses a heading hold that contradicts an alias profile.
apply_stack_opts() {
  if [ -n "$STACK_HH" ]; then
    if [ -n "$PROFILE_HH_ALIAS" ] && [ "$STACK_HH" != "${PROFILE_HEADING_HOLD:-on}" ]; then
      STACK_ERR="profile '$PROFILE' fixes heading hold ${PROFILE_HEADING_HOLD}; drop --heading-hold $STACK_HH or use the base profile"
      return 1
    fi
    PROFILE_HEADING_HOLD=$STACK_HH
  fi
  if [ -n "$STACK_LEAN$STACK_CAMERA" ] && [ -z "${PROFILE_LEAN:-}" ]; then
    STACK_ERR="profile '$PROFILE' has no --lean/--camera option (stock only)"
    return 1
  fi
  [ -z "$STACK_LEAN" ] || PROFILE_LEAN=$STACK_LEAN
  [ -z "$STACK_CAMERA" ] || PROFILE_CAMERA=$STACK_CAMERA
  if [ "$STACK_KICK" = on ] && [ -z "${PROFILE_KICK:-}" ]; then
    STACK_ERR="profile '$PROFILE' has no kick controller (--kick on is stock only)"
    return 1
  fi
  return 0
}
# fc_stack_options_set : true when some option needs an overlay (the profile asks; stock also builds one for the
# lie-down controller alone).
fc_stack_options_set() { [ -n "$STACK_SPEED_CAP" ] || [ -n "$STACK_BACK_CAP" ] || [ "${PROFILE_HEADING_HOLD:-on}" = off ] || [ "${PROFILE_LEAN:-off}" = on ] || [ "$STACK_KICK" = on ]; }
# _cam_effective : the onboard camera node is launched (lean off = stock list, or lean on + --camera on)
_cam_effective() { [ "${PROFILE_LEAN:-off}" = off ] || [ "${PROFILE_CAMERA:-off}" = on ]; }

# fc_stack_overlay KIND RUN [on|off liedown] : build + verify a fresh overlay (stack_overlay.py) in RUN/overlay
# with the start's options, record its JSON in RUN/stack.json, set OVERLAY_LAUNCH / OVERLAY_HW. Writes only
# under FC_ROOT. Any failure returns 1, so the profile refuses to start (before any motion).
fc_stack_overlay() {
  local kind=$1 run=$2 liedown=${3:-off} res args=()
  [ ! -e "$run/overlay" ] || { fc_log "stack overlay: $run/overlay already exists; refusing"; return 1; }
  [ -z "$STACK_SPEED_CAP" ] || args+=(--speed-cap "$STACK_SPEED_CAP")
  [ -z "$STACK_BACK_CAP" ] || args+=(--back-cap "$STACK_BACK_CAP")
  args+=(--heading-hold "${PROFILE_HEADING_HOLD:-on}" --liedown "$liedown")
  [ -z "${PROFILE_LEAN:-}" ] || args+=(--lean "$PROFILE_LEAN" --camera "${PROFILE_CAMERA:-off}")
  [ "$STACK_KICK" != on ] || args+=(--kick on)
  res=$(python3 "$HERE/stack_overlay.py" "$kind" "$run/overlay" --root "$FC_ROOT" "${args[@]}") && [ -n "$res" ] ||
    { fc_log "STACK OVERLAY ($kind ${args[*]}) COULD NOT BE BUILT/VERIFIED: refusing to start (see above)"; return 1; }
  printf '%s\n' "$res" > "$run/stack.json"
  OVERLAY_LAUNCH=$(python3 -c 'import json,sys; print(json.load(sys.stdin)["launch"])' <<< "$res")
  OVERLAY_HW=$(dirname "$OVERLAY_LAUNCH")
  fc_log "stack overlay verified in $run/overlay: $kind ${args[*]}"
}
# fc_stack_record RUN : the start's options when no overlay is built (stock defaults, nothing changed).
fc_stack_record() {
  local lean=null cam=null   # profiles without the option: unknown; stock without overlay = stock list
  if [ -n "${PROFILE_LEAN:-}" ]; then lean="\"$PROFILE_LEAN\""; if _cam_effective; then cam=true; else cam=false; fi; fi
  printf '{"kind":null,"verified":null,"overlay":false,"speed_cap":null,"speed_cap_effective":0.49,"back_cap":null,"back_cap_effective":0.3,"heading_hold":"%s","liedown":null,"lean":%s,"not_launched":[],"camera":%s}\n' \
    "${PROFILE_HEADING_HOLD:-on}" "$lean" "$cam" > "$1/stack.json"
}
_stack_field() { python3 -c 'import json,sys
try: v=json.load(open(sys.argv[1])).get(sys.argv[2])
except Exception: v=None
print("" if v is None else (json.dumps(v) if isinstance(v,(dict,list)) else v))' "$1" "$2"; }

# run/active = three lines: profile, run dir, boot id. Written by start before the starter is spawned, removed by
# stop once nothing is left running. It says which stack is fcctl's; whether that stack lives is profile_alive.
active_profile() { [ -f "$FC_RUN/active" ] && sed -n 1p "$FC_RUN/active"; }
active_run() { [ -f "$FC_RUN/active" ] && sed -n 2p "$FC_RUN/active"; }
boot_id() { cat /proc/sys/kernel/random/boot_id 2>/dev/null || echo unknown; }
active_stale() {  # the active file was written during an earlier boot (line 3 = boot id; absent = unknown)
  local b; b=$(sed -n 3p "$FC_RUN/active" 2>/dev/null)
  [ -n "$b" ] && [ "$b" != "$(boot_id)" ]
}

foreign_stack() {  # robot processes fcctl did not start
  local pids p mine=" "
  for r in launch starter; do p=$(fc_pid "$r") && mine+="$p "; done
  pids=$(pgrep -f 'ros2_control_node|persistent_session.py|ros2 launch' 2>/dev/null) || return 1
  [ -n "$(active_profile)" ] && ! active_stale && return 1   # ours
  for p in $pids; do [[ "$mine" == *" $p "* ]] || return 0; done
  return 1
}

# The fcctl lock (fd 9 on run/lock): start, stop, bridge start, cam start and i2c-recover hold it; non-blocking, a
# second one dies with "another fcctl command is running". It ends with the process or with unlock. ready / getup /
# down hold their own ready.lock (fd 8) and run these commands as children (started with 8>&-, so a child never
# holds ready.lock).
lock() { exec 9> "$FC_RUN/lock"; flock -n 9 || die "another fcctl command is running"; }
unlock() { exec 9>&-; }

# ---------------------------------------------------------------- ROS queries (rclpy, no daemon)
# rosq probe [CMD_TOPIC] | rosq controllers | rosq switch "<activate...>" "<deactivate...>" -> one compact JSON line.
# probe waits until the DDS graph settles (2-8 s; a fixed 1.5 s spin missed the mux, see rosq.py); each service
# wait has a 10 s discovery budget (FC_ROSQ_WAIT_S; was 3 s, too short right after a stack start).
rosq() { timeout 30 python3 "$HERE/rosq.py" "$@"; }

# _legs_down JSON : the controller manager answered and no leg controller is active (robot limp/lying).
_legs_down() { local st; st=$(_legs "$1"); [[ "$st" == *'"reachable":true'* && "$st" == *'"active_legs":[]'* ]]; }

# fc_lie_down : deactivate the leg controllers (the stock R3 action: kp=0, kd=estop_kd, i.e. a damped
# collapse), then CONFIRM from a fresh controller list that none is active. 0 = confirmed; 1 = not confirmed
# (LIE_WHY says why). LIE_JSON = the switch result. Never decides on the switch reply alone.
fc_lie_down() {
  local q i st
  LIE_WHY=""
  LIE_JSON=$(rosq switch "" "$PROFILE_LEG_CONTROLLERS" 2>> "$FC_LOGS/ready.log")
  q=$LIE_JSON
  _legs_down "$q" && return 0
  for i in 1 2 3; do
    sleep 1
    q=$(rosq controllers 2>> "$FC_LOGS/ready.log")
    _legs_down "$q" && return 0
  done
  st=$(_legs "$q")
  if [[ "$st" != *'"reachable":true'* ]]; then LIE_WHY="controller manager not answering, state unknown"
  else LIE_WHY="leg controller still active: $(python3 -c 'import json,sys; print(" ".join(json.loads(sys.argv[1])["active_legs"]))' "$st" 2>/dev/null)"; fi
  return 1
}

# fc_gentle_down RUN : stock gentle lie-down. If this run loaded the lie-down controller (RUN/stack.json) and a
# leg controller is active, hand the legs to it with ONE STRICT switch (walker off + lie-down on in the same
# controller-manager cycle, or nothing changes): its init blend lowers the body from the current pose to the
# lying pose under position control (kp 7.5 / kd 0.25, like standing up), then it holds the pose. The caller
# waits GENTLE_WAIT s (blend + FC_LIEDOWN_HOLD_S), then deactivates (fc_lie_down): the robot rests on its belly.
# 0 = lowering started; 1 = not available or refused (GENTLE_WHY; nothing changed: the caller drops as before);
# 2 = nothing to do (no leg controller active). Sim evidence: sim/liedown_sim.py.
fc_gentle_down() {
  local run=$1 ctl init q sw st
  GENTLE_WHY="" GENTLE_WAIT=0
  ctl=$(_stack_field "$run/stack.json" liedown | python3 -c 'import json,sys
try: d=json.loads(sys.stdin.read() or "null"); print("%s %s" % (d["controller"], d["init_s"]))
except Exception: print("")')
  local i
  for i in 1 2 3; do   # a missed discovery must not turn the lowering into a drop ("not loaded")
    q=$(rosq controllers 2>> "$FC_LOGS/ready.log")
    [[ "$q" == *'"controllers":{'* ]] && break
  done
  if [ -z "$ctl" ] || [ -z "${PROFILE_LIEDOWN:-}" ]; then
    _legs_down "$q" && { GENTLE_WHY="no leg controller active"; return 2; }
    GENTLE_WHY="no lie-down controller in this run (FC_LIEDOWN=0 or an older start)"; return 1
  fi
  read -r ctl init <<< "$ctl"
  [[ "$q" == *'"controllers":{'* ]] || { GENTLE_WHY="controller manager not answering after 3 tries"; return 1; }
  st=$(python3 -c 'import json,sys
try: c=json.loads(sys.argv[1]).get("controllers") or {}
except Exception: c={}
legs=[x for x in sys.argv[3].split() if x != sys.argv[2] and c.get(x) == "active"]
print("%s %s" % (c.get(sys.argv[2], "missing"), "active" if legs else "none"))' "$q" "$ctl" "$PROFILE_LEG_CONTROLLERS")
  case "$st" in
    "missing "*) GENTLE_WHY="$ctl not loaded (controller manager: ${q:0:80})"; return 1 ;;
    *" none") GENTLE_WHY="no leg controller active"; return 2 ;;
    "active "*) GENTLE_WHY="$ctl already active with another leg controller"; return 1 ;;
  esac
  sw=$(rosq switch "$ctl" "$PROFILE_LEG_CONTROLLERS" strict 2>> "$FC_LOGS/ready.log")
  st=$(python3 -c 'import json,sys
try: c=json.loads(sys.argv[1]).get("controllers") or {}
except Exception: c={}
others=[x for x in sys.argv[3].split() if x != sys.argv[2] and c.get(x) == "active"]
print("ok" if c.get(sys.argv[2]) == "active" and not others else "no")' "$sw" "$ctl" "$PROFILE_LEG_CONTROLLERS")
  if [ "$st" != ok ]; then GENTLE_WHY="STRICT switch to $ctl not accepted ($(_json_field "$sw" error))"; return 1; fi
  GENTLE_WAIT=$(awk -v a="$init" -v b="${FC_LIEDOWN_HOLD_S:-1.0}" 'BEGIN { print a + b }')
  return 0
}

# fc_bridge_park : ask the running bridge to PARK (SIGUSR1): from then on it publishes only zero, but it keeps
# admitting packets, so a link E-STOP (and its fallen cutoff) can still switch the legs off (the bridge's --legs
# include the lie-down controller) while the robot is lowered. 0 = the bridge confirmed in its log within 1 s;
# 1 = no bridge or no confirmation (the caller stops it instead, as before: no link E-STOP while lowering).
fc_bridge_park() {
  local pid log=$FC_LOGS/bridge.log size i
  pid=$(fc_pid bridge) || return 1
  size=$(stat -c %s "$log" 2>/dev/null || echo 0)
  kill -USR1 "$pid" 2>/dev/null || return 1
  for i in $(seq 20); do
    tail -c +$((size + 1)) "$log" 2>/dev/null | grep -q "PARKED pid=$pid" && return 0
    sleep 0.05
  done
  return 1
}

# fc_bridge_parked : the running bridge was parked (a down/stop that did not finish): ready restarts it.
fc_bridge_parked() { local pid; pid=$(fc_pid bridge) || return 1; grep -q "PARKED pid=$pid" "$FC_LOGS/bridge.log" 2>/dev/null; }

_estopped() { [ -f "$FC_RUN/estop.json" ]; }
_estop_why() { local w; w=$(_stack_field "$FC_RUN/estop.json" reason); echo "${w:-unknown}"; }

# fc_lower_wait SECONDS : wait out the lie-down blend + hold, checking every 0.1 s for the bridge's e-stop latch
# (link E-STOP or fallen cutoff: the bridge has already sent the deactivation, which stops the blend at once).
# 0 = done; 3 = aborted (LOWER_WHY = latch reason). R3 aborts too (the stock estop_controller lists the
# lie-down controller via the overlay) but leaves no latch: the following confirmed deactivation covers it.
fc_lower_wait() {
  local end
  LOWER_WHY=""
  end=$(awk -v a="$(_now)" -v b="$1" 'BEGIN { printf "%.3f", a + b }')
  while :; do
    _estopped && { LOWER_WHY=$(_estop_why); return 3; }
    awk -v a="$(_now)" -v e="$end" 'BEGIN { exit !(a < e) }' || return 0
    sleep 0.1
  done
}

# fc_topology_wait SECONDS : (profile env sourced) wait until rosq reports the velocity topology ok.
fc_topology_wait() {
  local end=$(($(fc_mono) + $1)) verdict last=""
  while :; do
    verdict=$(rosq probe "$PROFILE_CMD_TOPIC" 2>/dev/null | python3 -c '
import json, sys
try:
    m = json.loads(sys.stdin.read())["mux"]
except Exception:
    print("BAD no probe"); sys.exit()
print(("OK /cmd_vel<-%s %s->%s teleop=%s" % (m["cmd_vel_pubs"], m["topic"], m["topic_subs"], m["teleop_pubs"]))
      if m["ok"] else "BAD " + "; ".join(m["problems"]))')
    if [ "${verdict%% *}" = OK ]; then fc_log "topology ${verdict#OK }"; return 0; fi
    [ "$verdict" != "$last" ] && { fc_log "topology not ok: ${verdict#BAD }"; last=$verdict; }
    [ "$(fc_mono)" -lt "$end" ] || return 1
    sleep 1
  done
}

# ---------------------------------------------------------------- commands
# _battery_read : {"pct":N,"volts":V} from the stock script's "Battery:<tab>78%<tab>16.20V", or nothing
FC_BATTERY_SCRIPT=${FC_BATTERY_SCRIPT:-$HOME/pupperv3-monorepo/robot/utils/check_batt_voltage.py}
_battery_read() {
  timeout 5 python3 "$FC_BATTERY_SCRIPT" | sed -n 's/^Battery:[[:space:]]*\([0-9]*\)%[[:space:]]*\([0-9.]*\)V.*/{"pct":\1,"volts":\2}/p' | head -1
}
cmd_battery() {
  [ -f "$FC_BATTERY_SCRIPT" ] || die "battery script not found: $FC_BATTERY_SCRIPT (set FC_BATTERY_SCRIPT)"
  local b err=$FC_RUN/battery.err
  b=$(_battery_read 2> "$err")
  [ -n "$b" ] || die "no battery reading: $(tail -1 "$err" 2>/dev/null | cut -c1-160)"
  printf '{"ok":true,"battery":%s,"wall_power":%s}\n' "$b" \
    "$(python3 -c 'import json,sys; print("true" if json.loads(sys.argv[1])["volts"] < 5 else "false")' "$b")"
}

# status : read-only, no lock, one JSON line. Gathers facts (pidfiles, the run dir's READY / FAILED, a rosq probe of
# the live graph when the profile is alive, the latch file, temperature, Wi-Fi power save) and lets readiness.py
# reduce them to "phase" / "light". The probe waits for the ROS graph to settle, so status takes at least 2 s on a
# running stack. It sends nothing to the stack (FC_STATUS_BATTERY=1 adds a read of the ADC on the shared I2C bus).
cmd_status() {
  local prof run alive=false stack=false foreign=false q='null' bpid=''
  # heat.py (0.5 s CPU sample + python start) runs while the ROS probe settles, not after it
  local heat_out=$FC_RUN/status_heat.$$
  ( timeout 5 python3 "$HERE/heat.py" 2>/dev/null | tail -1 > "$heat_out" ) &
  local heat_pid=$!
  prof=$(active_profile || true); run=$(active_run || true)
  if [ -n "$prof" ] && load_profile "$prof" > /dev/null && profile_alive "$run"; then alive=true; fi
  pgrep -f ros2_control_node > /dev/null && stack=true
  foreign_stack && foreign=true
  if $alive; then profile_env; q=$(rosq probe "$PROFILE_CMD_TOPIC" 2>/dev/null) || q='null'; [ -n "$q" ] || q='null'; fi
  bpid=$(fc_pid bridge || true)
  local cpid; cpid=$(fc_pid cam || true)
  local temp thr batt='null'
  temp=$(vcgencmd measure_temp 2>/dev/null | sed -n "s/temp=\([0-9.]*\).*/\1/p")
  thr=$(vcgencmd get_throttled 2>/dev/null | sed -n 's/throttled=//p')
  if [ "${FC_STATUS_BATTERY:-0}" = 1 ]; then  # opt-in: reads the ADC on the shared I2C bus
    batt=$(_battery_read 2>/dev/null); [ -n "$batt" ] || batt='null'
  fi
  local stale=false; active_stale && stale=true
  local heat; wait "$heat_pid" 2>/dev/null; heat=$(cat "$heat_out" 2>/dev/null); rm -f "$heat_out"
  [[ "$heat" == \{*\} ]] || heat='null'
  FC_HEAT=$heat FC_CAM_PID=$cpid FC_WIFI_PS=$(fc_wifi_ps) FC_BRIDGE_LOG=$FC_LOGS/bridge.log python3 - "$prof" "$run" "$alive" "$stack" "$foreign" "$bpid" "${temp:-}" "${thr:-}" "$q" "$batt" \
    "$(cat /proc/loadavg)" "$(fc_pid starter || true)" "${PROFILE_HEADING_HOLD:-}" \
    "${PROFILE_WALKER:-}" "${PROFILE_LEG_CONTROLLERS:-}" "$stale" "$HERE" "$FC_RUN/boot.json" "$FC_RUN/estop.json" <<'PY'
import json, os, sys, time
prof, run, alive, stack, foreign, bpid, temp, thr, q, batt, load, starter, hh = sys.argv[1:14]
walker, legs, stale, here, boot_file, latch_file = sys.argv[14:20]
sys.path.insert(0, here)
import readiness
overlay, st_rec = None, None
try:  # the start's options (fc_stack_overlay / fc_stack_record); older runs have none
    with open(os.path.join(run, "stack.json")) as f:
        st_rec = json.load(f)
    if st_rec.get("policy"):    # heading-hold-off policy of the overlay
        overlay = {"kind": st_rec.get("kind"), "verified": st_rec.get("verified"), "policy": st_rec.get("policy"),
                   "sha256": st_rec.get("sha256"), "heading_hold": st_rec.get("hh_policy")}
except (OSError, ValueError, AttributeError):
    st_rec = None
if st_rec and st_rec.get("heading_hold") in ("on", "off"):
    hh = st_rec["heading_hold"]
estop = None
if os.path.exists(latch_file):  # the bridge's e-stop latch (fail closed: unreadable still counts)
    try:
        with open(latch_file) as f:
            estop = json.load(f)
    except (OSError, ValueError):
        estop = {"reason": "unreadable_latch_file"}
ready = bool(run) and os.path.exists(os.path.join(run, "READY"))


def bridge_error(path):
    """The first FATAL / spin error line of the newest bridge run in its log, or None (status: why it is gone)."""
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 65536))
            lines = f.read().decode(errors="replace").splitlines()
    except OSError:
        return None
    err = None
    for ln in lines:
        if ln.startswith("[bridge] udp "):          # a newer start
            err = None
        elif err is None and ln.startswith(("[bridge] FATAL", "[bridge] spin error")):
            err = ln[:300]
    return err


imu_cal = None
try:  # accel bias calibration (imu/imu_level.py): stored file vs what the running driver logged at start
    sys.path.insert(0, os.path.join(here, "imu"))
    import imu_level
    try:
        with open(imu_level.DEFAULT_CAL) as f:
            stored = json.load(f)
        stored = {"accel_bias_chip": stored.get("accel_bias_chip"), "measured_utc": stored.get("measured_utc"),
                  "raw_tilt_deg": stored.get("raw_tilt_deg")}
    except (OSError, ValueError):
        stored = None
    log = ""
    if run:
        try:
            with open(os.path.join(run, "robot.log"), errors="replace") as f:
                log = f.read()
        except OSError:
            pass
    b, applied = imu_level.applied_bias_from_log(log)
    imu_cal = {"file": imu_level.DEFAULT_CAL, "stored": stored, "applied": b if applied else None,
               "driver_supports_cal": applied is not None if run else None}
except Exception as error:  # status must never fail on this
    imu_cal = {"error": repr(error)}
ros = json.loads(q) if q and q != "null" else None
mux = (ros or {}).get("mux") or {}
failed = bool(run) and os.path.exists(os.path.join(run, "FAILED"))
ph = readiness.phase({  # noqa
    "profile": prof, "profile_alive": alive == "true", "starting": bool(starter), "ready": ready,
    "start_failed": failed, "stale": stale == "true", "foreign_stack": foreign == "true",
    "ros2_control_node": stack == "true", "ros": ros, "bridge_alive": bool(bpid),
    "walker": walker, "leg_controllers": legs.split()})
ctl = readiness.legs((ros or {}).get("controllers"), walker, legs.split()) if ros else None
try:  # written by 'fcctl.sh boot' (fc-boot.service)
    with open(boot_file) as f:
        boot = json.load(f)
except (OSError, ValueError):
    boot = None
detail = ph["detail"]
if estop is not None:
    detail = "E-STOPPED (%s): ready --confirm re-arms; " % estop.get("reason") + detail
print(json.dumps({
    "ok": True, "t": round(time.time(), 3), "host": os.uname().nodename,
    "phase": ph["phase"], "light": ph["light"], "phase_detail": detail,
    "estopped": estop is not None, "estop": estop,
    "walker": walker or None, "walker_active": ctl["walker_active"] if ctl else None,
    "active_legs": ctl["active_legs"] if ctl else None, "boot": boot,
    "profile": prof or None, "run_dir": run or None,
    "profile_alive": alive == "true", "starting": bool(starter), "ready": ready, "start_failed": failed,
    "heading_hold": (hh or None) if prof else None, "heading_hold_overlay": overlay,   # "on"/"off"; null = no profile
    # walker forward/jump-slot cap of the running stack: the start's --speed-cap, else the stock 0.49
    "speed_cap": ((st_rec or {}).get("speed_cap_effective") or 0.49) if prof else None,
    "speed_cap_source": ("overlay" if (st_rec or {}).get("speed_cap") is not None else "default") if prof else None,
    # walker max_vx_backward of the running stack: the start's --back-cap, else the stock 0.3
    "back_cap": ((st_rec or {}).get("back_cap_effective") or 0.3) if prof else None,
    "back_cap_source": ("overlay" if (st_rec or {}).get("back_cap") is not None else "default") if prof else None,
    "liedown": bool((st_rec or {}).get("liedown")) if prof else None,   # gentle lie-down controller loaded
    # --lean: launch nodes not started (foxglove_bridge, camera_node); camera = onboard camera node launched
    "lean": (st_rec or {}).get("lean") if prof else None,
    "not_launched": (st_rec or {}).get("not_launched") if prof else None,
    "camera": (st_rec or {}).get("camera") if prof else None,
    # --kick: the leg-kick controller loaded (stack.json kick record); the bridge then takes kick requests
    "kick": ("on" if (st_rec or {}).get("kick") else "off") if prof else None,
    "stack": st_rec,
    "imu_cal": imu_cal,   # accel bias: stored run/imu_cal.json vs applied by the running driver (v4)
    "ros2_control_node": stack == "true", "foreign_stack": foreign == "true",
    "mux_alive": mux.get("alive"), "mux_ok": mux.get("ok"),   # null = not probed (no live profile)
    "dds": (ros or {}).get("dds"), "discovery": (ros or {}).get("discovery"),
    "ros": ros,
    # last_error: a bridge that is not running ended with this FATAL / spin error line (bridge.log), else null
    "bridge": {"pid": int(bpid) if bpid else None, "alive": bool(bpid),
               "last_error": None if bpid else bridge_error(os.environ["FC_BRIDGE_LOG"])},
    "wifi_power_save": os.environ.get("FC_WIFI_PS") or "unknown",   # on|off|unknown (iw); on drops the link
    "cam": {"pid": int(os.environ["FC_CAM_PID"]) if os.environ.get("FC_CAM_PID") else None,   # cam start (POV feed)
            "alive": bool(os.environ.get("FC_CAM_PID"))},
    "temp_c": float(temp) if temp else None, "throttled": thr or None,
    "battery": json.loads(batt) if batt != "null" else None,
    "load": [float(x) for x in load.split()[:3]],
    # heat.py: CPU governor/MHz, fan state/rpm, top processes by CPU over 0.5 s (pct per core)
    "heat": json.loads(os.environ.get("FC_HEAT") or "null"),
}, separators=(",", ":")))
PY
}

# start <profile> --confirm : HOMES THE LEGS (the robot must be on the stand; --confirm is the operator saying so).
# Order: refuse if anything robot-like already runs (our profile, a start in progress, a foreign stack) -> new run
# dir + run/active -> touchscreen driver off the shared I2C bus -> spawn the detached starter (it builds the
# overlay and runs the profile's launch, so an ssh drop cannot interrupt homing) -> release the lock so `stop`
# works during homing -> wait up to 160 s for the run dir's READY or FAILED marker, relaying starter.log.
# On failure or timeout nothing is stopped here: the message says to run `stop`.
cmd_start() {
  local name="" confirm=""
  while [ $# -gt 0 ]; do
    case "$1" in
      --confirm) confirm=$1; shift ;;
      --speed-cap|--back-cap|--heading-hold|--lean|--camera|--kick) stack_opt "$1" "${2:-}" || die "$STACK_ERR"; shift 2 ;;
      -*) die "unknown start option '$1' (start <profile> --confirm [--speed-cap X] [--back-cap X] [--heading-hold on|off] [--lean on|off] [--camera on|off] [--kick on|off])" ;;
      *) [ -z "$name" ] || die "one profile only"; name=$1; shift ;;
    esac
  done
  [ -n "$name" ] || die "usage: start <profile> --confirm [--speed-cap X] [--back-cap X] [--heading-hold on|off]"
  [ "$confirm" = "--confirm" ] || die "start homes the legs: put the robot on the stand, then rerun with --confirm"
  [ -z "${FC_ROS_DOMAIN_ID:-}" ] || die "FC_ROS_DOMAIN_ID is for bridge tests only; unset it to start a stack"
  lock
  load_profile "$name"
  apply_stack_opts || die "$STACK_ERR"
  if _cam_effective && fc_alive cam; then   # the camera node needs the sensor 'cam start' (picamera2) holds
    fc_log "stopping the POV feed (cam): this stack launches the camera node"; fc_signal_group cam INT 5
  fi
  local prev; prev=$(active_profile || true)
  if [ -n "$prev" ]; then
    ( load_profile "$prev" && profile_alive "$(active_run)" ) && die "profile '$prev' is running; fcctl.sh stop first"
    fc_alive starter && die "profile '$prev' is still starting"
    fc_log "clearing stale state for '$prev'"; rm -f "$FC_RUN/active"
  fi
  pgrep -f 'ros2_control_node|persistent_session.py|ros2 launch' > /dev/null &&
    die "a robot stack/session not started by fcctl is running; refusing"
  local run; run=$FC_RUNS/$(date -u +%Y%m%dT%H%M%SZ)-$name
  mkdir -m 700 -p "$run"
  printf '%s\n%s\n%s\n' "$name" "$run" "$(boot_id)" > "$FC_RUN/active"
  # Touch shares I2C-1 with the IMU (Nov 25 bus hang): off while a stack runs, back on at stop (touch.sh).
  fc_log "touch: $(FC_RUN=$FC_RUN bash "$HERE/touch.sh" off 2>&1 | tail -1)"
  fc_log "!!! HOMING: starting '$name' moves the legs. Robot ON THE STAND, R3 in reach."
  fc_log "temp $(vcgencmd measure_temp 2>/dev/null) $(vcgencmd get_throttled 2>/dev/null) run $run"
  FC_STACK_SPEED_CAP=$STACK_SPEED_CAP FC_STACK_BACK_CAP=$STACK_BACK_CAP FC_STACK_HEADING_HOLD=$STACK_HH FC_STACK_LEAN=$STACK_LEAN FC_STACK_CAMERA=$STACK_CAMERA FC_STACK_KICK=$STACK_KICK \
    fc_spawn starter "$run/starter.log" bash "$HERE/fcctl.sh" _starter "$name" "$run" || die "could not spawn starter"
  unlock   # the starter now owns the start; 'stop' must work during homing
  local end=$(($(fc_mono) + 160)) shown=0
  while [ "$(fc_mono)" -lt "$end" ]; do
    if [ -f "$run/starter.log" ]; then
      local n; n=$(wc -l < "$run/starter.log"); [ "$n" -gt "$shown" ] && { tail -n +$((shown + 1)) "$run/starter.log" >&2; shown=$n; }
    fi
    [ -f "$run/READY" ] && break
    [ -f "$run/FAILED" ] && break
    fc_alive starter || { [ -f "$run/READY" ] || [ -f "$run/FAILED" ] || { touch "$run/FAILED"; break; }; }
    sleep 0.5
  done
  if [ -f "$run/READY" ]; then
    fc_log "ready. Next: on the floor 'fcctl.sh ready' (stands + bridge), or press X and 'fcctl.sh bridge start'."
    printf '{"ok":true,"profile":"%s","run_dir":"%s","walker":"%s","cmd_topic":"%s","heading_hold":"%s","speed_cap":%s,"back_cap":%s,"liedown":%s,"lean":%s,"camera":%s,"kick":"%s"}\n' \
      "$name" "$run" "$PROFILE_WALKER" "$PROFILE_CMD_TOPIC" "${PROFILE_HEADING_HOLD:-}" \
      "$(_stack_field "$run/stack.json" speed_cap_effective | grep -E '^[0-9.]+$' || echo null)" \
      "$(_stack_field "$run/stack.json" back_cap_effective | grep -E '^[0-9.]+$' || echo 0.3)" \
      "$([ -n "$(_stack_field "$run/stack.json" liedown)" ] && echo true || echo false)" \
      "$(_stack_field "$run/stack.json" lean | sed -nE 's/^(on|off)$/"\1"/p' | grep . || echo null)" \
      "$(_stack_field "$run/stack.json" camera | sed -nE 's/^True$/true/p; s/^False$/false/p' | grep . || echo null)" \
      "$([ -n "$(_stack_field "$run/stack.json" kick)" ] && echo on || echo off)"
  else
    fc_log "start failed or timed out; logs in $run. Run 'fcctl.sh stop' to clean up what was started."
    printf '{"ok":false,"profile":"%s","run_dir":"%s","error":"start failed"}\n' "$name" "$run"
    return 1
  fi
}

cmd__starter() {  # internal: runs detached so an ssh drop cannot interrupt homing
  local name=$1 run=$2
  load_profile "$name"
  apply_stack_opts || { fc_log "$STACK_ERR"; touch "$run/FAILED"; return 1; }
  fc_stack_record "$run"     # overwritten by fc_stack_overlay when the profile builds an overlay
  if profile_start "$run"; then touch "$run/READY"; fc_log "profile $name ready"
  else touch "$run/FAILED"; fc_log "profile $name failed"; fi
}

# bridge start|stop : the drive bridge (drive_bridge.py) alone; `ready` calls `bridge start` as its last step.
# start reads everything the bridge must agree on from the running stack: the vx ceiling, the lie-down and kick
# controllers (run dir stack.json), the walker and leg controller names (profile), and hands it the latch file, so a
# bridge started while e-stopped comes up latched (zero only). It does not check that the robot stands.
# stop = SIGINT (the bridge sends one zero Twist if it was publishing), SIGTERM after 5 s.
cmd_bridge() {
  local sub=${1:-} prof="" rid="" allow="" extra=()
  shift || true
  while [ $# -gt 0 ]; do
    case "$1" in
      --profile) prof=${2:-}; shift 2 || shift ;;
      --robot-id) rid=${2:-}; shift 2 || shift ;;
      --allow-from) allow=${2:-}; shift 2 || shift ;;
      --reset-replay|--no-imu-stop|--no-mux-guard) extra+=("$1"); shift ;;
      *) die "unknown bridge option '$1'" ;;
    esac
  done
  case "$sub" in
    start)
      lock
      fc_alive bridge && die "bridge already running (pid $(fc_pid bridge))"
      [ -n "$prof" ] || prof=$(active_profile || true)
      [ -n "$prof" ] || die "no running profile; use 'bridge start --profile <name>'"
      [ -n "$rid" ] || rid=$(sed -n 1p "$HERE/robot_id" 2>/dev/null || true)
      [[ "$rid" =~ ^[A-Za-z0-9_.-]{1,32}$ ]] || die "no robot id: re-run stage.sh or pass --robot-id <id>"
      [[ "$allow" =~ ^[0-9.,]*$ ]] || die "bad --allow-from '$allow'"
      load_profile "$prof"
      profile_env
      [ -n "${FC_ROS_DOMAIN_ID:-}" ] && export ROS_DOMAIN_ID=$FC_ROS_DOMAIN_ID
      # vx ceiling = the running stack's walker cap (stack.json speed_cap_effective: --speed-cap, else 0.49);
      # a run without stack.json (older start) keeps the historic 0.5
      local maxvx; maxvx=$(_stack_field "$(active_run)/stack.json" speed_cap_effective 2>/dev/null | grep -E '^[0-9.]+$' || echo 0.5)
      # IMU lie-down (drive_bridge --imu-lie): the run's lie-down controller + blend/hold time, as fc_gentle_down
      local lie=() ld ld_ctl ld_init; ld=$(_stack_field "$(active_run)/stack.json" liedown 2>/dev/null | python3 -c 'import json,sys
try: d=json.loads(sys.stdin.read() or "null"); print("%s %s" % (d["controller"], float(d["init_s"])))
except Exception: print("")')
      if [ -n "$ld" ] && [ -n "${PROFILE_LIEDOWN:-}" ]; then
        read -r ld_ctl ld_init <<< "$ld"
        lie=(--liedown "$ld_ctl" --liedown-wait "$(awk -v a="$ld_init" -v b="${FC_LIEDOWN_HOLD_S:-1.0}" 'BEGIN { print a + b }')")
      fi
      # leg kick (drive_bridge --kick): only when this run loaded the kick controller (stack.json kick)
      local kk; kk=$(_stack_field "$(active_run)/stack.json" kick 2>/dev/null | python3 -c 'import json,sys
try: d=json.loads(sys.stdin.read() or "null"); print("%s %s" % (d["controller"], float(d["init_s"]) + float(d["fade_s"])))
except Exception: print("")')
      if [ -n "$kk" ] && [ -n "${PROFILE_KICK:-}" ]; then
        local kk_ctl kk_blend; read -r kk_ctl kk_blend <<< "$kk"
        lie+=(--kick "$kk_ctl" --kick-blend-s "$kk_blend")
      fi
      fc_spawn bridge "$FC_LOGS/bridge.log" python3 -u "$HERE/drive_bridge.py" --profile "$prof" \
        --topic "$PROFILE_CMD_TOPIC" --imu-topic "$PROFILE_IMU_TOPIC" --port "${FC_BRIDGE_PORT:-9870}" \
        --robot-id "$rid" --key-file "$HERE/link.key" --state-file "$FC_RUN/bridge_state.json" \
        --max-vx "$maxvx" --walker "$PROFILE_WALKER" --legs "$PROFILE_LEG_CONTROLLERS" \
        --latch-file "$FC_RUN/estop.json" ${allow:+--allow-from "$allow"} "${lie[@]}" "${extra[@]}"
      # The wait gives a bridge that refuses its arguments, key or state file time to exit. Alive after 1.5 s is all
      # that is checked here; that the link works shows in the laptop's acks (a dead UDP thread makes the bridge exit).
      sleep 1.5
      fc_alive bridge || die "bridge exited (missing/loose link.key? bad state file?); see $FC_LOGS/bridge.log"
      [ -f "$FC_RUN/estop.json" ] && fc_log "bridge started LATCHED (run/estop.json): it publishes only zero until 'ready --confirm'"
      printf '{"ok":true,"bridge_pid":%s,"profile":"%s","robot_id":"%s","topic":"%s","domain":%s,"max_vx":%s,"estopped":%s}\n' \
        "$(fc_pid bridge)" "$prof" "$rid" "$PROFILE_CMD_TOPIC" "${ROS_DOMAIN_ID:-0}" "$maxvx" \
        "$([ -f "$FC_RUN/estop.json" ] && echo true || echo false)"
      ;;
    stop)
      fc_signal_group bridge INT 5 || die "bridge did not stop"
      echo '{"ok":true,"bridge":"stopped"}'
      ;;
    *) die "usage: bridge start [--profile P] [--robot-id ID] [--allow-from IP[,IP]] [--reset-replay] [--no-imu-stop] [--no-mux-guard] | bridge stop" ;;
  esac
}

# cam: the optional robot-POV MJPEG feed (camstream.py). Never in the control path; measured cost in README.
cmd_cam() {
  local sub=${1:-} width=160 fps=5 quality=60 port=${FC_CAM_PORT:-8090}
  shift || true
  while [ $# -gt 0 ]; do
    case "$1" in
      --width) width=${2:-}; shift 2 || shift ;;
      --fps) fps=${2:-}; shift 2 || shift ;;
      --quality) quality=${2:-}; shift 2 || shift ;;
      *) die "unknown cam option '$1' (cam start [--width W] [--fps F] [--quality Q] | cam stop)" ;;
    esac
  done
  case "$sub" in
    start)
      [[ "$width" =~ ^[0-9]+$ ]] && [ "$width" -ge 64 ] && [ "$width" -le 640 ] || die "--width needs 64..640 (got '$width')"
      [[ "$fps" =~ ^[0-9]+([.][0-9]+)?$ ]] && awk -v v="$fps" 'BEGIN { exit !(v >= 1 && v <= 15) }' || die "--fps needs 1..15 (got '$fps')"
      [[ "$quality" =~ ^[0-9]+$ ]] && [ "$quality" -ge 20 ] && [ "$quality" -le 90 ] || die "--quality needs 20..90 (got '$quality')"
      lock
      fc_alive cam && die "cam already running (pid $(fc_pid cam)); 'cam stop' first"
      # A running stack that launched the camera node owns the sensor: subscribe to its topic (read-only).
      # Otherwise (lean stock = no camera node, or no stack) open the sensor here.
      local src=picamera2 prof run cam_node
      prof=$(active_profile || true); run=$(active_run || true)
      if [ -n "$prof" ] && _profile_ok "$prof" && load_profile "$prof" && profile_alive "$run"; then
        cam_node=$(_stack_field "$run/stack.json" camera 2>/dev/null)
        if [ "$cam_node" != False ]; then src=ros; profile_env; fi
      fi
      fc_spawn cam "$FC_LOGS/cam.log" python3 -u "$HERE/camstream.py" --source "$src" --width "$width" --fps "$fps" \
        --quality "$quality" --port "$port" || die "could not spawn camstream"
      # Up only when it has served a frame: poll its /health every 0.5 s for FC_CAM_WAIT_S (10) s; none = stop it.
      local i frames=0
      for i in $(seq "$(( ${FC_CAM_WAIT_S:-10} * 2 ))"); do
        sleep 0.5
        fc_alive cam || break
        frames=$(python3 -c 'import json,sys,urllib.request
try: print(int(json.load(urllib.request.urlopen(sys.argv[1], timeout=1))["frames"]))
except Exception: print(0)' "http://127.0.0.1:$port/health")
        [ "$frames" -gt 0 ] && break
      done
      if [ "$frames" -le 0 ]; then
        fc_signal_group cam INT 3
        die "camstream ($src) gave no frame (sensor busy or no camera topic?); see $FC_LOGS/cam.log"
      fi
      local ip; ip=$(hostname -I 2>/dev/null | awk '{print $1}')
      printf '{"ok":true,"cam_pid":%s,"source":"%s","url":"http://%s:%s/stream.mjpg","width":%s,"fps":%s,"quality":%s}\n' \
        "$(fc_pid cam)" "$src" "${ip:-127.0.0.1}" "$port" "$width" "$fps" "$quality"
      ;;
    stop)
      fc_signal_group cam INT 5 || die "cam did not stop"
      echo '{"ok":true,"cam":"stopped"}'
      ;;
    *) die "usage: cam start [--width W] [--fps F] [--quality Q] | cam stop" ;;
  esac
}

# walk | rest : a bare controller switch for hand tests. walk activates the walker (the robot stands) with none of
# ready's checks: no --confirm, no e-stop latch check, no tilt gate. rest deactivates the leg controllers (damped
# drop), unconfirmed. Neither takes a lock.
cmd_walk() {  # walk | rest
  local prof; prof=$(active_profile || true); [ -n "$prof" ] || die "no running profile"
  load_profile "$prof"; profile_env
  if [ "$1" = walk ]; then rosq switch "$PROFILE_WALKER" "$PROFILE_LEG_CONTROLLERS"
  else rosq switch "" "$PROFILE_LEG_CONTROLLERS"; fi
}

# stop [--force] : never cuts motor power under a standing robot. If the stack has a leg controller that
# cannot be confirmed inactive (and ros2_control_node runs and the profile reached READY), it refuses and
# leaves the stack running. --force overrides: UNSAFE, a standing robot then drops with the motors off.
# Order, and why:
#   1. POV feed off. Bridge: parked if the stack is READY (it stops sending motion but can still take a link
#      E-STOP during the lowering), otherwise stopped.
#   2. Starter stopped (a stop during homing must not race a start that is still launching things).
#   3. Legs: already e-stopped -> no lowering; READY -> gentle lie-down (fc_gentle_down + fc_lower_wait); never
#      READY -> no lowering either.
#   4. Parked bridge stopped, then fc_lie_down: deactivate and CONFIRM from a fresh controller list. From here on
#      no bridge runs: if the confirmation fails and stop refuses, the link E-STOP is gone; gamepad R3 and
#      `fcctl.sh estop` still work.
#   5. Only then profile_stop (teleop, mux, then the launch, which runs ros2_control_node, the process that drives
#      the motors). Stopping the launch under a standing robot would drop it with the motors off.
#   6. run/active removed and the touchscreen driver bound back only if nothing fcctl started is left running.
cmd_stop() {
  local force=0
  case "${1:-}" in --force) force=1 ;; "") ;; *) die "usage: stop [--force]" ;; esac
  lock
  local rc=0 prof run deact='null' parked=0
  prof=$(active_profile || true); run=$(active_run || true)
  fc_signal_group cam INT 5 || rc=1   # the optional POV feed (cam start) never outlives a stop
  # A READY stack with a bridge: park it (zero only, link E-STOP still armed) for the lie-down; else stop it now.
  if [ -n "$prof" ] && [ -f "$run/READY" ] && fc_bridge_park; then parked=1; fc_log "bridge parked (zero only; link E-STOP armed)"
  else fc_signal_group bridge INT 5 || rc=1; fi   # bridge publishes one zero Twist on exit
  if [ -z "$prof" ]; then echo "{\"ok\":$([ $rc = 0 ] && echo true || echo false),\"stopped\":null}"; return $rc; fi
  load_profile "$prof"
  fc_signal_group starter TERM 3 || rc=1
  fc_adopt_orphans
  if profile_alive "$run"; then
    profile_env
    local g=0
    if _estopped; then g=4; GENTLE_WHY="e-stopped ($(_estop_why))"
    elif [ -f "$run/READY" ]; then fc_gentle_down "$run"; g=$?; else g=1; GENTLE_WHY="stack never reached READY"; fi
    case $g in
      0) fc_log "lowering under position control (lie-down controller, ${GENTLE_WAIT} s; link E-STOP / R3 abort)"
         if fc_lower_wait "$GENTLE_WAIT"; then fc_log "lowered; deactivating leg controllers (resting on its belly)"
         else fc_log "LOWERING ABORTED by E-STOP ($LOWER_WHY): legs switched off part-way (damped drop); confirming"; fi ;;
      2) fc_log "no leg controller active; confirming before stopping" ;;
      4) fc_log "$GENTLE_WHY: the bridge already switched the legs off; confirming before stopping" ;;
      *) fc_log "gentle lie-down unavailable ($GENTLE_WHY): deactivating leg controllers, a standing robot WILL DROP (damped, same as R3)" ;;
    esac
    [ $parked = 0 ] || { fc_signal_group bridge INT 5 || rc=1; parked=0; }
    # Confirmed lying: go on. Not confirmed: go on only if ros2_control_node is not running (motors not driven),
    # if the stack never reached READY (still homing / loading, where the robot is expected on the stand), or
    # with --force; else refuse and leave the stack running.
    if fc_lie_down; then
      sleep 1
    elif ! pgrep -f ros2_control_node > /dev/null; then
      fc_log "ros2_control_node not running: motors are not driven; stopping"
    elif [ ! -f "$run/READY" ]; then
      fc_log "lie-down not confirmed ($LIE_WHY) but the stack never reached READY (homing/loading); stopping"
    elif [ $force = 1 ]; then
      fc_log "--force: stopping although not confirmed lying ($LIE_WHY). UNSAFE if it is standing."
    else
      fc_log "STILL STANDING? $LIE_WHY: stack left running. Use R3 or support the robot, then stop again (--force = unsafe)"
      printf '{"ok":false,"stopped":null,"run_dir":"%s","error":"%s","left_running":"stack","deactivate":%s}\n' \
        "$run" "$(jesc "not confirmed lying ($LIE_WHY): use R3 or support the robot; stack left running (stop --force is unsafe)")" \
        "$(_raw_json "$LIE_JSON")"
      return 1
    fi
    deact=$(_raw_json "$LIE_JSON")
  fi
  [ $parked = 0 ] || fc_signal_group bridge INT 5 || rc=1
  profile_stop "$run" || rc=1
  local left=""
  for r in launch teleop mux starter bridge; do fc_alive "$r" && left+="$r "; done
  if [ -z "$left" ] && ! profile_alive "$run"; then rm -f "$FC_RUN/active"; fc_log "touch: $(FC_RUN=$FC_RUN bash "$HERE/touch.sh" on 2>&1 | tail -1)"; else rc=1; fi
  printf '{"ok":%s,"stopped":"%s","run_dir":"%s","left_running":"%s","deactivate":%s}\n' \
    "$([ $rc = 0 ] && echo true || echo false)" "$prof" "$run" "$left" "$deact"
  return $rc
}

# ---------------------------------------------------------------- ready / down / boot (JSON-lines progress)
# Each progress line: {"phase":P,"ok":bool,"elapsed":s,"msg":text,...}; the last line has "done":true.
# Exit codes of ready / getup (the last line's "exit" when not 0): 0 done; 1 a step failed ("at" names it) or
# another ready / down holds the lock; 2 bad arguments; 3 needs --confirm (homing, standing or a re-arm was not
# confirmed); 4 the software stand was not accepted in time; 5 IMU not level at rest; 6 not upright, or no IMU
# reading for the tilt gate; 7 no running stack (getup, --no-home); 8 getup on an IMU-fault latch; 9 a new e-stop
# latch appeared during the command.
# down: 0, 1 (lie-down not confirmed, or the stack stop incomplete), 2 bad arguments.
# _elapsed : seconds since the command began (READY_T0). The escaper below makes a string safe inside JSON quotes.
_elapsed() { awk -v a="$(_now)" -v b="${READY_T0:-0}" 'BEGIN { printf "%.1f", a - b }'; }
jesc() { local s=${1//\\/\\\\}; s=${s//\"/\\\"}; s=${s//$'\n'/ }; s=${s//$'\t'/ }; s=${s//$'\r'/ }; printf '%s' "$s"; }
emit() {  # emit PHASE true|false MSG [RAW_JSON_TAIL starting with ,]
  printf '{"phase":"%s","ok":%s,"elapsed":%s,"msg":"%s"%s}\n' "$1" "$2" "$(_elapsed)" "$(jesc "$3")" "${4:-}"
  fc_log "$1: $3"
}
ready_fail() {  # ready_fail AT MSG EXIT. A re-arm that fails before its legs-off is confirmed stays E-STOPPED (_relatch)
  _relatch
  emit error false "$2" ",\"at\":\"$1\",\"exit\":$3,\"done\":true"; exit "$3"
}
_json_field() { python3 -c 'import json,sys
try: print(json.loads(sys.argv[1]).get(sys.argv[2]) or "")
except Exception: print("")' "$1" "$2"; }
_legs() { python3 "$HERE/readiness.py" legs "$1" "$PROFILE_WALKER" "$PROFILE_LEG_CONTROLLERS"; }
_profile_ok() { [[ "$1" =~ ^[a-z0-9_]+$ ]] && [ -f "$HERE/profiles/$1.sh" ]; }
_raw_json() { if [[ "$1" == \{*\} ]]; then printf '%s' "$1"; else printf 'null'; fi; }

# _wait_start RUN TIMEOUT : wait for the (already running) starter to finish; heartbeat every 5 s.
_wait_start() {
  local run=$1 end=$(($(fc_mono) + $2)) beat now
  beat=$(fc_mono)
  while now=$(fc_mono); [ "$now" -lt "$end" ]; do
    [ -f "$run/READY" ] && return 0
    [ -f "$run/FAILED" ] && return 1
    fc_alive starter || { [ -f "$run/READY" ]; return; }
    [ $((now - beat)) -ge 5 ] && { emit starting true "homing / loading controllers"; beat=$now; }
    sleep 0.5
  done
  return 1
}

# imu_rest_check : one JSON line, tilt from the published orientation over 2 s (imu/imu_level.py check).
# "ok": true/false against FC_READY_IMU_MAX_DEG (default 6 = ImuHealth warn); "ok": null = no samples.
# Profiles (and the tests' fake profile) may override it.
imu_rest_check() {
  FC_IMU_TOPIC=$PROFILE_IMU_TOPIC timeout 30 python3 "$HERE/imu/imu_level.py" check --seconds 2 \
    --max-deg "${FC_READY_IMU_MAX_DEG:-6}"
}

# upright_check : one JSON line, tilt at rest from the published orientation (imu/imu_level.py check over 1 s;
# the same quaternion tilt the bridge's fallen cutoff and ImuHealth use). Needs the stack (the IMU broadcaster),
# not the legs or the bridge. "ok": null = no samples. Profiles (and the tests' fake profile) may override it.
upright_check() {
  FC_IMU_TOPIC=$PROFILE_IMU_TOPIC timeout 25 python3 "$HERE/imu/imu_level.py" check --seconds 1 \
    --max-deg "${FC_UPRIGHT_MAX_DEG:-25}"
}

# _upright_gate : BEFORE any stand. The walker's own fall stop (max_body_angle) is skipped during its init blend, so
# a stand on a robot lying on its side runs the policy sideways (recorded falls rested at 70-137 deg). Refuses
# (exit 6, nothing moved, the latch kept) when not upright; with no IMU verdict refuses too unless
# --skip-imu-check (the operator checked it by eye; never for getup).
_upright_gate() {
  UPRIGHT_DONE=1
  [ -n "${PROFILE_IMU_TOPIC:-}" ] || { fc_log "profile has no IMU topic: tilt gate skipped"; return 0; }
  local u t lim=${FC_UPRIGHT_MAX_DEG:-25}
  profile_env   # ROS environment + domain for the read-only IMU subscriber (it may run before step 2's profile_env)
  u=$(upright_check 2>> "$FC_LOGS/ready.log" | grep '^{' | tail -1)
  t=$(_json_field "$u" tilt_deg)
  if [[ "$u" == *'"ok": true'* ]]; then fc_log "upright: tilt ${t:-?} deg (limit $lim)"; return 0; fi
  if [[ "$u" == *'"ok": false'* ]]; then
    emit error false "robot not upright (tilt ${t:-?} deg, limit $lim): set it on its belly or feet, then Get up" \
      ",\"at\":\"upright\",\"upright\":false,\"tilt_deg\":${t:-null},\"exit\":6,\"done\":true"
    exit 6
  fi
  if [ -n "$skip_imu" ] && [ -z "${GETUP:-}" ]; then
    fc_log "tilt gate: no IMU verdict (${u:-no output}); --skip-imu-check: operator vouches the robot is upright"
    return 0
  fi
  emit error false "cannot confirm the robot is upright: no IMU reading yet ($(_json_field "$u" error)); nothing moved. Press again (a fresh process can be slow to get its first sample); if it repeats, check the IMU (fcctl.sh status); Ready --skip-imu-check only after checking it by eye" \
    ",\"at\":\"upright\",\"upright\":null,\"exit\":6,\"done\":true"
  exit 6
}

# _ready_estop_check : a NEW e-stop latch during ready / getup (step 0 cleared the old one): fcctl.sh estop or a
# link E-STOP / fallen cutoff from a running bridge. Stop here, send nothing more; the latch stays (exit 9).
_ready_estop_check() {
  _estopped || return 0
  ready_fail estop "E-STOP latched during $([ -n "${GETUP:-}" ] && echo 'Get up' || echo 'Ready') ($(_estop_why)): stopped, nothing more sent; legs off by the E-STOP. Check the robot, then Ready / Get up re-arms" 9
}

# _relatch (from ready_fail) : a re-arm (step 0 archived the latch) that ends before step 2 saw the legs off puts the latch back: the
# robot stays E-STOPPED and the next Ready / Get up cycles the walker again. Without it the next press found no
# latch and a walker still reading "active" while limp, said "already standing" and ended READY (Dec 3 audit).
# A newer latch (an E-STOP during this Ready) is kept. Reads cmd_ready's rearmed / rearm_arch / why; cmd_ready sets
# rearmed back to 0 once the legs are confirmed off (from there a failed Ready is an ordinary lying robot).
_relatch() {
  [ "${rearmed:-0}" = 1 ] || return 0
  _estopped && return 0
  mv -f "${rearm_arch:-}" "$FC_RUN/estop.json" 2> /dev/null ||
    ( umask 077; printf '{"reason":"%s","by":"fcctl ready: re-arm not finished"}\n' "$(jesc "${why:-unknown}")" > "$FC_RUN/estop.json" )
  fc_log "re-arm not finished: e-stop latch (${why:-unknown}) put back"
}

# _stand_why SWITCH_JSON : the stand refusal in words for the progress line
_stand_why() {
  local why; why=$(_json_field "$1" error)
  [ -n "$1" ] || why="controller_manager not reachable (rosq gave no answer)"
  case "$why" in
    "") echo "switch refused" ;;
    *"not reachable"*) echo "controller manager not answering yet ($why)" ;;
    *) echo "$why" ;;
  esac
}

# getup : `ready --confirm` with GETUP=1. The flag makes cmd_ready refuse instead of homing (no running stack),
# refuse on an IMU-fault latch, and never accept --skip-imu-check for the tilt gate.
cmd_getup() {
  [ $# -eq 0 ] || ready_fail args "getup takes no arguments (it uses the running stack; Ready for anything else)" 2
  GETUP=1 cmd_ready --confirm
}

# ready : homed -> playing. With getup, the only command that clears the e-stop latch, and (with walk) the only one
# that stands the robot. Steps in order; one already done is skipped, so a second press is harmless:
#   gate  stack already homed: the tilt gate, before anything is changed (a refusal leaves the latch in place)
#   0     latch present: needs --confirm; stop the latched bridge, move the latch to logs/ (rearmed=1)
#   1     stack: running -> wait for READY, the requested options must match it. Not running -> needs --confirm,
#         homes on the stand and ends at "homed" (unless --stand-now)
#   2     stand: list the controllers; after a re-arm, deactivate legs that still read active and confirm it
#         (rearmed=0 from there); then activate the walker (needs --confirm), with retries; wait for it to settle
#   2b    IMU near level at rest, else stop before the bridge (robot left standing)
#   3     Wi-Fi power save off, then the bridge. It comes last, so until here the laptop's link E-STOP has nothing
#         to talk to: `estop` over ssh and gamepad R3 are the stops during steps 0-2
#   4     verify walker active, velocity topology ok, bridge alive
# _ready_estop_check runs before each controller list, each stand request and the bridge start: a latch that
# appeared meanwhile ends the command there (exit 9). ready_fail puts an archived latch back while rearmed=1. Two
# exits bypass it and leave the latch archived: the just-homed exit 0 and the tilt gate's exit 6 when the gate runs
# after step 0. Both happen only right after a fresh stack start (a start by this command or one found in progress).
cmd_ready() {
  local name="" confirm="" stand_now="" bridge=1 a rearmed=0 rearm_arch="" skip_imu="" no_home=""
  UPRIGHT_DONE=""
  READY_T0=$(_now)
  while [ $# -gt 0 ]; do
    a=$1; shift
    case "$a" in
      --confirm) confirm=1 ;;
      --stand-now) stand_now=1 ;;
      --no-home) no_home=1 ;;
      --no-bridge) bridge=0 ;;
      --skip-imu-check) skip_imu=1 ;;
      --speed-cap|--back-cap|--heading-hold|--lean|--camera|--kick) stack_opt "$a" "${1:-}" || ready_fail args "$STACK_ERR" 2; shift ;;
      -*) ready_fail args "unknown option '$a' (ready [profile] [--confirm [--stand-now]] [--no-home] [--no-bridge] [--skip-imu-check] [--speed-cap X] [--back-cap X] [--heading-hold on|off] [--lean on|off] [--camera on|off] [--kick on|off])" 2 ;;
      *) [ -z "$name" ] || ready_fail args "one profile only" 2; name=$a ;;
    esac
  done
  [ -z "${FC_ROS_DOMAIN_ID:-}" ] || ready_fail args "FC_ROS_DOMAIN_ID is for bridge tests only; unset it" 2
  # ready.lock is held until this process exits. `estop` finds a running ready / getup through it (_ready_kill).
  exec 8> "$FC_RUN/ready.lock"
  flock -n 8 || ready_fail args "another 'ready' or 'down' is running" 1
  # cur = the profile fcctl has running or starting in this boot; empty means going on would start a stack = homing.
  local cur="" prev; prev=$(active_profile || true)
  if [ -n "$prev" ] && ! active_stale && _profile_ok "$prev"; then
    if fc_alive starter || ( load_profile "$prev" > /dev/null && profile_alive "$(active_run)" ); then cur=$prev; fi
  fi
  if [ -n "${GETUP:-}" ]; then   # never homes: a dead stack means the robot goes back on the stand
    [ -n "$cur" ] || ready_fail stack "stack not running: needs Ready with homing (on the stand)" 7
    ! fc_alive starter || ready_fail stack "a stack start (homing) is in progress: wait for it, then Ready" 7
  fi
  # --no-home (the UI's Ready): the app's status check may be stale (stack died since): never home on the floor
  [ -z "$no_home" ] || [ -n "$cur" ] ||
    { emit error false "not homed (stack not running): put it on the stand and press Home" \
        ",\"action\":\"refused\",\"at\":\"not_homed\",\"exit\":7,\"done\":true"; exit 7; }
  [ -n "$name" ] || name=$cur
  [ -n "$name" ] || ready_fail args "no profile running: ready <profile> --confirm" 2
  _profile_ok "$name" || ready_fail args "unknown profile '$name' (have: $(cd "$HERE/profiles" && ls *.sh | sed 's/\.sh$//' | tr '\n' ' '))" 2
  [ -z "$cur" ] || [ "$cur" = "$name" ] || ready_fail profile "profile '$cur' is running, not '$name': fcctl.sh down first" 1
  load_profile "$name"
  apply_stack_opts || ready_fail args "$STACK_ERR" 2
  emit begin true "profile $name${GETUP:+ (get up: no homing)}" ",\"profile\":\"$name\",\"walker\":\"$PROFILE_WALKER\"${GETUP:+,\"getup\":true}"
  if [ -n "${GETUP:-}" ] && [ -f "$FC_RUN/estop.json" ]; then   # an IMU fault is not a fall: it stays down
    local gwhy; gwhy=$(_stack_field "$FC_RUN/estop.json" reason)
    case "${gwhy:-unknown}" in
      imu_*) ready_fail imu_fault "IMU fault latch (${gwhy}): stays down. Check the IMU (fcctl.sh status; i2c-recover / imu-level), then Ready" 8 ;;
    esac
  fi
  # Stack already up and homed: the tilt gate runs before anything changes (the latch stays if it refuses).
  if [ -n "$cur" ] && ! fc_alive starter && [ -f "$(active_run)/READY" ]; then _upright_gate; fi

  # 0. e-stop latch (SPEC v1.1): only a confirmed Ready re-arms. Stop the latched bridge, clear the latch;
  # step 2 then cycles the walker (an e-stopped controller can still read "active" while limp).
  if [ -f "$FC_RUN/estop.json" ]; then
    local why; why=$(_stack_field "$FC_RUN/estop.json" reason)
    if [ -z "$confirm" ]; then
      emit needs_confirm false "E-STOPPED (${why:-unknown}): the legs were switched off and the bridge is latched. Check the robot, then rerun with --confirm to re-arm" \
        ",\"profile\":\"$name\",\"estop\":\"$(jesc "${why:-unknown}")\",\"exit\":3,\"done\":true"
      exit 3
    fi
    if fc_alive bridge; then
      bash "$HERE/fcctl.sh" bridge stop > /dev/null 2>> "$FC_LOGS/ready.log" 8>&- || ready_fail rearm "latched bridge did not stop; see ~/fc-v1/logs/bridge.log" 1
    fi
    rearm_arch=$FC_LOGS/estop-$(date -u +%Y%m%dT%H%M%SZ).json
    mv -f "$FC_RUN/estop.json" "$rearm_arch" 2>/dev/null || rm -f "$FC_RUN/estop.json"
    rearmed=1
    emit rearmed true "e-stop (${why:-unknown}) cleared by the operator; standing up again" ",\"estop\":\"$(jesc "${why:-unknown}")\""
  fi

  # 1. stack up and homed
  local run
  if [ -n "$cur" ]; then
    run=$(active_run)
    if fc_alive starter; then
      emit starting true "a start is already in progress (boot service or another operator); waiting for READY"
      _wait_start "$run" 200 || ready_fail starting "start failed or timed out; see $run/starter.log, then fcctl.sh down" 1
    fi
    [ -f "$run/READY" ] || ready_fail starting "profile running but never READY; fcctl.sh down, then ready $name --confirm" 1
    # Requested stack options must match the running stack (changing them means a new start = homing).
    local have_cap have_hh have_back have_lean have_cam have_kick
    # one python start for the six fields (was five starts; ~0.1 s each on the Pi)
    IFS='|' read -r have_cap have_back have_hh have_lean have_cam have_kick < <(python3 -c 'import json,sys
try: d=json.load(open(sys.argv[1]))
except Exception: d={}
f=lambda k: "" if d.get(k) is None else str(d[k])
print("|".join([f(k) for k in ("speed_cap_effective","back_cap_effective","heading_hold","lean","camera")] + ["on" if d.get("kick") else "off"]))' "$run/stack.json")
    have_cap=${have_cap:-0.49}; have_back=${have_back:-0.3}; have_hh=${have_hh:-${PROFILE_HEADING_HOLD:-on}}
    if { [ -n "$STACK_SPEED_CAP" ] && ! awk -v a="$STACK_SPEED_CAP" -v b="$have_cap" 'BEGIN { exit !((a - b) ^ 2 < 1e-6) }'; } ||
       { [ -n "$STACK_HH" ] && [ "$STACK_HH" != "$have_hh" ]; }; then
      ready_fail profile "running stack has speed cap $have_cap / heading hold $have_hh, requested ${STACK_SPEED_CAP:-$have_cap} / ${STACK_HH:-$have_hh}: fcctl.sh down first (the next start homes the legs)" 1
    fi
    if [ -n "$STACK_BACK_CAP" ] && ! awk -v a="$STACK_BACK_CAP" -v b="$have_back" 'BEGIN { exit !((a - b) ^ 2 < 1e-6) }'; then
      ready_fail profile "running stack has back cap $have_back, requested $STACK_BACK_CAP: fcctl.sh down first (the next start homes the legs)" 1
    fi
    if { [ -n "$STACK_LEAN" ] && [ "$STACK_LEAN" != "$have_lean" ]; } ||
       { [ "$STACK_CAMERA" = on ] && [ "$have_cam" != True ]; } ||
       { [ "$STACK_CAMERA" = off ] && [ "$have_cam" = True ] && [ "$have_lean" = on ]; }; then
      ready_fail profile "running stack has lean ${have_lean:-?} / camera ${have_cam:-?}, requested --lean ${STACK_LEAN:-same} --camera ${STACK_CAMERA:-same}: fcctl.sh down first (the next start homes the legs)" 1
    fi
    if [ -n "$STACK_KICK" ] && [ "$STACK_KICK" != "$have_kick" ]; then
      ready_fail profile "running stack has kick $have_kick, requested --kick $STACK_KICK: fcctl.sh down first (the next start homes the legs)" 1
    fi
    emit homed true "homed (already running)" ",\"run_dir\":\"$run\",\"speed_cap\":$have_cap,\"back_cap\":$have_back,\"heading_hold\":\"$have_hh\""
  else
    if [ -z "$confirm" ]; then
      emit needs_confirm false "stack not running: starting it HOMES THE LEGS. Put the robot on the stand, then rerun with --confirm" \
        ",\"profile\":\"$name\",\"exit\":3,\"done\":true"
      exit 3
    fi
    emit starting true "starting $name: HOMING THE LEGS (robot on the stand)"
    local out=$FC_RUN/ready_start.out spid beat rc res now
    beat=$(fc_mono)
    local sopts=()
    [ -z "$STACK_SPEED_CAP" ] || sopts+=(--speed-cap "$STACK_SPEED_CAP")
    [ -z "$STACK_BACK_CAP" ] || sopts+=(--back-cap "$STACK_BACK_CAP")
    [ -z "$STACK_HH" ] || sopts+=(--heading-hold "$STACK_HH")
    [ -z "$STACK_LEAN" ] || sopts+=(--lean "$STACK_LEAN")
    [ -z "$STACK_CAMERA" ] || sopts+=(--camera "$STACK_CAMERA")
    [ -z "$STACK_KICK" ] || sopts+=(--kick "$STACK_KICK")
    bash "$HERE/fcctl.sh" start "$name" --confirm "${sopts[@]}" > "$out" 2>> "$FC_LOGS/ready.log" 8>&- &
    spid=$!
    while kill -0 "$spid" 2> /dev/null; do
      sleep 0.5
      now=$(fc_mono)
      [ $((now - beat)) -ge 5 ] && { emit starting true "homing / loading controllers"; beat=$now; }
    done
    wait "$spid"; rc=$?
    res=$(grep '^{' "$out" | tail -1)
    run=$(active_run || true)
    [ "$rc" = 0 ] && [[ "$res" == *'"ok":true'* ]] ||
      ready_fail starting "start failed: $(_json_field "$res" error) (logs: ${run:-~/fc-v1/runs}; then fcctl.sh down)" 1
    if [ -z "$stand_now" ]; then  # it just homed on the stand: standing up there is not the goal
      emit homed true "homed. Move the robot from the stand to the floor, then run ready again" \
        ",\"run_dir\":\"$run\",\"next\":\"ready\",\"done\":true"
      exit 0
    fi
    emit homed true "homed, controllers loaded, mux ok (--stand-now: standing on the stand)" ",\"run_dir\":\"$run\""
  fi

  # Just started (or a start was in progress): the gate runs before the stand.
  [ -n "$UPRIGHT_DONE" ] || _upright_gate
  # 2. stand: the same SwitchController request the gamepad X sends (activate the walker, deactivate the
  # other leg controllers, BEST_EFFORT). Not accepted: retry it (FC_READY_STAND_TRIES at once, then every
  # FC_READY_STAND_RETRY_S until FC_READY_OPERATOR_S). There is no gamepad on the floor (Dec 2): the retry is the
  # way through a controller manager that a fresh rosq participant has not discovered yet (Dec 2 red, 02:39).
  # A new e-stop latch (fcctl.sh estop, a link E-STOP) ends it at once: nothing more is sent.
  profile_env
  local st sw n=0 tries=${FC_READY_STAND_TRIES:-3}
  # the stand decision reads only the controllers: `rosq controllers` answers in ~1 s; `rosq probe` also waits for
  # the DDS graph to settle (>= 2 s) for a topology this step never reads (step 4 verifies it once the bridge is up)
  while :; do
    _ready_estop_check
    st=$(_legs "$(rosq controllers 2>> "$FC_LOGS/ready.log")")
    [[ "$st" == *'"reachable":true'* ]] && break
    n=$((n + 1))
    [ "$n" -lt "$tries" ] || ready_fail stand "controller manager not answering after $n tries (fcctl.sh status: is the stack healthy?)" 1
    emit standing_up true "controller list retry $((n + 1))/$tries: controller manager not answering yet"
  done
  if [ "$rearmed" = 1 ] && [[ "$st" != *'"active_legs":[]'* ]]; then
    # after an e-stop a leg controller may still read active while limp (its estop flag clears only on activation)
    st=$(_legs "$(rosq switch "" "$PROFILE_LEG_CONTROLLERS" 2>> "$FC_LOGS/ready.log")")
    # legs off counts only on a real answer: with none, _legs also says "active_legs":[], and the stand below then
    # found the limp walker "already active" = READY on a limp robot. Not confirmed: stay latched (ready_fail).
    [[ "$st" == *'"reachable":true'* && "$st" == *'"active_legs":[]'* ]] ||
      ready_fail rearm "could not deactivate the e-stopped leg controllers (no answer, or still active): still E-STOPPED, press Get up / Ready again; if it repeats, fcctl.sh down" 1
  fi
  rearmed=0   # legs confirmed off (or the walker truly active after the cycle's list): no latch to put back from here
  if [[ "$st" == *'"walker_active":true'* ]]; then
    emit standing true "already standing on $PROFILE_WALKER"
  else
    if [ -z "$confirm" ]; then  # standing takes load: always an explicit operator action
      emit needs_confirm false "homed but not standing: standing up MOVES THE ROBOT. Clear the area, then rerun with --confirm" \
        ",\"profile\":\"$name\",\"exit\":3,\"done\":true"
      exit 3
    fi
    emit standing_up true "activating $PROFILE_WALKER (software stand: the request the gamepad X sends)"
    # Budget (each rosq run ends by its own 22 s, see rosq.py): at least FC_READY_STAND_TRIES tries, retrying for
    # FC_READY_OPERATOR_S (default 10 s) from the first; then fail with "press Ready again" (ready.lock is free
    # again, so Lie down works). Worst case ~3 x 25 s when the manager never answers.
    local why hint=${PROFILE_STAND_HINT:-press X on the gamepad} op_s=${FC_READY_OPERATOR_S:-10}
    local retry_s=${FC_READY_STAND_RETRY_S:-2} t_stand end now
    t_stand=$(fc_mono); end=$((t_stand + op_s))
    n=0
    while :; do
      _ready_estop_check          # right before every stand request
      n=$((n + 1))
      sw=$(rosq switch "$PROFILE_WALKER" "$PROFILE_LEG_CONTROLLERS" 2>> "$FC_LOGS/ready.log")
      st=$(_legs "$sw")
      [[ "$st" == *'"walker_active":true'* ]] && break
      why=$(_stand_why "$sw")
      now=$(fc_mono)
      if [ "$n" -ge "$tries" ] && [ "$now" -ge "$end" ]; then
        ready_fail waiting_operator "software stand not accepted after $n tries in $((now - t_stand)) s (last: $why): nothing moved, press Ready again (fcctl.sh status if it repeats)" 4
      fi
      if [ "$n" -lt "$tries" ]; then
        emit standing_up true "software stand retry $((n + 1))/$tries: $why"
        sleep 1
      else
        # the gamepad X stands it too, if one happens to be connected: secondary, never the plan
        emit waiting_operator true "software stand retry $((n + 1)): $why (retrying every ${retry_s} s for up to $op_s s; $hint also works)" \
          ",\"action\":\"retrying the software stand\",\"tries\":$n"
        sleep "$retry_s"
      fi
      profile_alive "$run" || ready_fail waiting_operator "stack exited while standing up; fcctl.sh down" 1
    done
    emit standing true "$PROFILE_WALKER active${n:+ (software stand, try $n)}; settling ${FC_READY_SETTLE_S:-3} s (blend to stance, then policy fade-in)"
    sleep "${FC_READY_SETTLE_S:-3}"
    _ready_estop_check
  fi
  # 2b. IMU sanity at rest (rca-20261127-tilt): standing still, the IMU should read near level. A bad accel
  # calibration otherwise surfaces seconds later as a cryptic imu_tilt lie-down. Fails BEFORE the bridge,
  # robot left standing (gamepad R3 / fcctl.sh down work as usual).
  if [ -z "$skip_imu" ] && [ -n "${PROFILE_IMU_TOPIC:-}" ]; then
    local ic; ic=$(imu_rest_check 2>> "$FC_LOGS/ready.log" | grep '^{' | tail -1)
    if [[ "$ic" == *'"ok": false'* ]]; then
      ready_fail imu "$(_json_field "$ic" error) [robot left STANDING without the bridge: fcctl.sh down; --skip-imu-check overrides]" 5
    elif [[ "$ic" == *'"ok": true'* ]]; then
      fc_log "IMU at rest OK: $ic"
    else
      fc_log "IMU at-rest check gave no verdict (continuing; the bridge guard still applies): ${ic:-no output}"
    fi
  fi
  if [ "$bridge" = 0 ]; then emit standing true "standing; bridge not started (--no-bridge)" ',"done":true'; exit 0; fi

  # 3. bridge
  fc_wifi_ps_off 2>> "$FC_LOGS/ready.log"
  _ready_estop_check            # right before the bridge start
  if fc_bridge_parked; then   # left parked (zero only) by an interrupted down/stop: replace it
    bash "$HERE/fcctl.sh" bridge stop > /dev/null 2>> "$FC_LOGS/ready.log" 8>&- || ready_fail bridge "parked bridge did not stop; see ~/fc-v1/logs/bridge.log" 1
  fi
  if fc_alive bridge; then
    emit bridge true "bridge already running (pid $(fc_pid bridge))"
  else
    local b; b=$(bash "$HERE/fcctl.sh" bridge start 2>> "$FC_LOGS/ready.log" 8>&- | grep '^{' | tail -1)
    [[ "$b" == *'"ok":true'* ]] || ready_fail bridge "bridge start failed: $(_json_field "$b" error)" 1
    emit bridge true "bridge up" ",\"bridge\":$(_raw_json "$b")"
  fi

  # 4. verify the whole chain once more (a fresh participant: retry a missed discovery, never call it "inactive")
  for n in 1 2 3; do
    st=$(_legs "$(rosq probe "$PROFILE_CMD_TOPIC" 2>> "$FC_LOGS/ready.log")")
    [[ "$st" == *'"reachable":true'* ]] && break
    [ "$n" = 3 ] || emit verify true "final check retry $((n + 1))/3: controller manager not answering yet"
  done
  [[ "$st" == *'"reachable":true'* ]] ||
    ready_fail verify "final check: controller manager not answering after 3 tries (discovery); the robot may be standing with the bridge up: E-STOP or Lie down, then fcctl.sh status" 1
  if [[ "$st" != *'"walker_active":true'* ]]; then
    _estopped && ready_fail estop "E-STOP latched during Ready ($(_estop_why)): legs off; Ready / Get up re-arms" 9
    ready_fail verify "walker no longer active (the controller manager says so: tilt cutoff, E-STOP or R3?)" 1
  fi
  if [[ "$st" != *'"mux_ok":true'* ]]; then  # one probe can be a partial DDS view: recheck for up to 15 s
    fc_topology_wait 15 2>> "$FC_LOGS/ready.log" ||
      ready_fail verify "velocity topology not ok: $(rosq probe "$PROFILE_CMD_TOPIC" 2> /dev/null | python3 -c 'import json,sys
try: print("; ".join(json.load(sys.stdin)["mux"]["problems"]))
except Exception: print("probe failed")') (fcctl.sh status)" 1
  fi
  fc_alive bridge || ready_fail verify "bridge exited; see ~/fc-v1/logs/bridge.log" 1
  emit ready true "ready to play" ",\"profile\":\"$name\",\"run_dir\":\"$run\",\"done\":true"
}

# down [--keep-stack] [--force] : park the bridge (zero only, link E-STOP still armed), lie down (stock: the
# lie-down controller lowers it, with an e-stop check every 0.1 s; else leg controllers off = damped collapse,
# same as R3), stop the bridge, CONFIRM no leg controller is active, then stop the stack. Not confirmed ->
# abort, stack left running, exit 1 (--force stops anyway: UNSAFE, a standing robot drops with the motors off).
# A link E-STOP / fallen cutoff during the lowering aborts it (the bridge switches the legs off: damped drop from
# part-way down); down then carries on (confirm, stop) and its last line carries "aborted":"<reason>".
#
# Why this order: the bridge is parked, not stopped, before the lowering, so the laptop's E-STOP still has a
# listener while the body is on its way down; it is stopped before the deactivation is confirmed; the stack (motor
# drive) is stopped last, and without --force only for a robot confirmed lying (--keep-stack: not at all). The
# e-stop latch is neither set nor cleared here.
# _down_bridge_stop : `bridge stop` as a child, reported as the bridge_stopped line (a failure does not end down).
_down_bridge_stop() {
  local b; b=$(bash "$HERE/fcctl.sh" bridge stop 2>> "$FC_LOGS/ready.log" 8>&- | grep '^{' | tail -1)
  if [[ "$b" == *'"ok":true'* ]]; then emit bridge_stopped true "bridge stopped (sent one zero)"
  else emit bridge_stopped false "bridge stop: $(_json_field "$b" error)"; fi
}
cmd_down() {
  local keep=0 force=0 a
  READY_T0=$(_now)
  for a in "$@"; do
    case "$a" in --keep-stack) keep=1 ;; --force) force=1 ;; *) ready_fail args "usage: down [--keep-stack] [--force]" 2 ;; esac
  done
  exec 8> "$FC_RUN/ready.lock"
  flock -n 8 || ready_fail args "another 'ready' or 'down' is running" 1
  emit begin true "down$([ $keep = 1 ] && echo ' --keep-stack')$([ $force = 1 ] && echo ' --force')"
  local prof run alive=0 parked=0 aborted=""; prof=$(active_profile || true); run=$(active_run || true)
  if [ -z "$prof" ] || active_stale || ! _profile_ok "$prof"; then
    _down_bridge_stop
    emit down true "no fcctl profile running" ',"done":true'; exit 0
  fi
  load_profile "$prof"
  profile_alive "$run" && alive=1
  # keep the bridge up (parked: zero only) while the robot is lowered, so the link E-STOP can still act
  if [ $alive = 1 ] && [ -f "$run/READY" ] && fc_bridge_park; then
    parked=1; emit bridge_parked true "bridge parked: publishes only zero; the link E-STOP stays armed while it lies down"
  else
    _down_bridge_stop
  fi
  if [ $alive = 1 ]; then
    profile_env
    # g: 0 lowering started (lie-down controller active); 2 no leg controller active; 4 e-stop latch present (no
    # hand-over: the legs are taken to be off already, fc_lie_down below still deactivates and confirms); anything
    # else = no gentle lie-down available, the deactivation below drops a standing robot (damped).
    local g=1 gentle=false
    if _estopped; then g=4; GENTLE_WHY="e-stopped ($(_estop_why)): the legs were already switched off"
    elif [ -f "$run/READY" ]; then fc_gentle_down "$run"; g=$?; else GENTLE_WHY="stack never reached READY"; fi
    case $g in
      0) gentle=true
         emit lowering true "lowering the body under position control (lie-down controller, ${GENTLE_WAIT} s). Abort: E-STOP (Esc) or R3 = legs off, damped drop" ',"gentle":true'
         if ! fc_lower_wait "$GENTLE_WAIT"; then
           gentle=false aborted=$LOWER_WHY
           emit aborted false "LOWERING ABORTED by E-STOP ($aborted): the bridge switched the legs off part-way (damped drop); confirming" \
             ",\"gentle\":false,\"estop\":\"$(jesc "$aborted")\""
         fi ;;
      2) ;;
      4) emit lowering true "$GENTLE_WHY; confirming" ',"gentle":false' ;;
      *) emit lowering true "gentle lie-down unavailable ($GENTLE_WHY): switching the legs off, a standing robot WILL DROP (damped, like R3). Support it if needed" ',"gentle":false' ;;
    esac
    [ $parked = 0 ] || { _down_bridge_stop; parked=0; }
    if fc_lie_down; then
      if [ "$gentle" = true ]; then
        emit lying_down true "lowered, then leg controllers off (confirmed): resting on its belly" ",\"gentle\":true,\"switch\":$(_raw_json "$LIE_JSON")"
      else
        emit lying_down true "leg controllers off (confirmed): damped collapse, the same as R3" ",\"gentle\":false,\"switch\":$(_raw_json "$LIE_JSON")${aborted:+,\"aborted\":\"$(jesc "$aborted")\"}"
      fi
      sleep "${FC_DOWN_SETTLE_S:-1.5}"
    elif [ $force = 1 ]; then
      emit lying_down false "NOT confirmed lying ($LIE_WHY); --force: continuing (UNSAFE)" ",\"switch\":$(_raw_json "$LIE_JSON")"
    else
      emit error false "still standing? lie-down not confirmed ($LIE_WHY): use R3 or support the robot. Stack left running; down --force is unsafe" \
        ",\"at\":\"lying_down\",\"switch\":$(_raw_json "$LIE_JSON"),\"stack\":\"running\",\"exit\":1,\"done\":true"
      exit 1
    fi
  fi
  [ $parked = 0 ] || _down_bridge_stop
  local ab=${aborted:+,\"aborted\":\"$(jesc "$aborted")\"}
  if [ $keep = 1 ]; then
    emit down true "lying down, stack kept homed: ready stands it again without homing" ",\"stack\":\"kept\"$ab,\"done\":true"; exit 0
  fi
  local s; s=$(bash "$HERE/fcctl.sh" stop $([ $force = 1 ] && echo --force) 2>> "$FC_LOGS/ready.log" 8>&- | grep '^{' | tail -1)
  if [[ "$s" == *'"ok":true'* ]]; then emit down true "stack stopped" ",\"stop\":$(_raw_json "$s")$ab,\"done\":true"
  else emit down false "stop incomplete: $(_json_field "$s" error) $(_json_field "$s" left_running) still running (fcctl.sh status)" ",\"stop\":$(_raw_json "$s"),\"exit\":1,\"done\":true"; exit 1; fi
}

# ---------------------------------------------------------------- estop (the operator E-STOP over ssh)
# The app's E-STOP sends signed UDP to the drive bridge, which starts only at the END of ready. During Home,
# Ready, a stuck stand or a start nothing listened (Dec 2 red: ~15 presses, nothing happened), and a Ready running
# at the press went on to stand the robot. The app now also runs `fcctl.sh estop` over ssh when no bridge acks or
# an op is in flight; by hand it is the stop that needs no gamepad and no bridge.
#   1. latch run/estop.json (the bridge's latch file: same place, 0600, "reason"); an existing latch is kept.
#      ready/getup re-arm only with --confirm, as after a link E-STOP.
#   2. kill a running ready / getup (the ready.lock holder whose command is "fcctl.sh ready|getup", frozen with
#      SIGSTOP first so it cannot fork more, and its whole process tree: rosq queries, sleeps, the start waiter),
#      so it can never stand the robot afterwards; re-latch if it had removed the latch meanwhile. A running
#      `down` (same lock) is left alone: it reads the latch, aborts the lowering and switches the legs off.
#   3. a running bridge gets SIGUSR2: it latches and does its R3 action with warm ROS clients (no new process, no
#      discovery), waits up to FC_ESTOP_BRIDGE_S (3) for its "R3 confirmed". A bridge that never advertised USR2
#      (older code still running) is parked instead (zero only).
#   4. stack starting / homing (the starter alive): `fcctl.sh stop` (never --force; stop goes ahead before READY)
#      = motors no longer driven, legs limp on the stand. Stack up and the bridge did not confirm: /emergency_stop
#      + deactivate every active leg controller (rosq estop = the bridge's R3 action: legs off, damped drop),
#      confirmed from a fresh list, up to 3 tries. No fcctl stack (or one fcctl did not start): nothing ROS is touched.
# Never takes the fcctl lock, idempotent, one JSON line; "ok": the latch is set and the legs are confirmed off,
# or no fcctl stack runs, or the starting stack was stopped.
_estop_write_latch() {  # atomic 0600, like drive_bridge.py write_latch
  local tmp=$FC_RUN/estop.json.tmp$$
  ( umask 077; printf '{"reason":"operator_ssh","by":"fcctl estop","t_wall":%s,"pid":%s,"profile":"%s"}\n' \
      "$(date +%s)" "$$" "$(active_profile 2>/dev/null || true)" > "$tmp" ) && mv -f "$tmp" "$FC_RUN/estop.json" &&
    { sync "$FC_RUN/estop.json" 2>/dev/null || true; }
}
# _ready_kill : prints the pids of the ready / getup commands it killed (nothing = none was running)
_ready_kill() {
  local lock f pid cmd tops=() all=() q i k
  [ -e "$FC_RUN/ready.lock" ] || return 0
  lock=$(readlink -f "$FC_RUN/ready.lock")
  for f in $(find /proc/[0-9]*/fd -maxdepth 1 -lname "$lock" 2> /dev/null); do
    pid=${f#/proc/}; pid=${pid%%/*}
    [ "$pid" = "$$" ] && continue
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2> /dev/null)
    [[ "$cmd" =~ fcctl\.sh\ (ready|getup)(\ |$) ]] && tops+=("$pid")
  done
  [ ${#tops[@]} -gt 0 ] || return 0
  # freeze each process before listing its children (no new fork can slip out), then KILL the whole tree
  q=("${tops[@]}"); i=0
  while [ "$i" -lt "${#q[@]}" ]; do
    kill -STOP "${q[$i]}" 2> /dev/null && all+=("${q[$i]}")
    for k in $(pgrep -P "${q[$i]}" 2> /dev/null); do q+=("$k"); done
    i=$((i + 1))
  done
  [ ${#all[@]} -eq 0 ] || kill -KILL "${all[@]}" 2> /dev/null
  echo "${tops[*]}"
}
cmd_estop() {
  [ $# -eq 0 ] || die "usage: estop"
  local t0 latch=kept killed bridge=none legs=none stack=none ok=true msg prof run q i s
  t0=$(_now)
  # Latch first, so a ready / getup that is still running stops at its next _ready_estop_check even before it is
  # killed below; written again if the killed command had just archived it (its step 0).
  if _estopped; then latch="kept ($(_estop_why))"; else _estop_write_latch && latch=written || { latch=FAILED; ok=false; }; fi
  killed=$(_ready_kill)
  if [ -n "$killed" ]; then
    fc_log "estop: killed ready/getup (pid $killed)"
    _estopped || { _estop_write_latch && latch="written (after the cancelled ready)"; }
  fi
  local bpid blog=$FC_LOGS/bridge.log size by_bridge=""
  if bpid=$(fc_pid bridge); then
    if grep -q "signals pid=$bpid: .*USR2 e-stop" "$blog" 2> /dev/null; then
      # the live bridge has warm ROS clients: its R3 action is the first effect (no new ROS process, no discovery)
      size=$(stat -c %s "$blog" 2> /dev/null || echo 0)
      kill -USR2 "$bpid" 2> /dev/null
      bridge="signalled (latched, R3 action)"
      for i in $(seq "$(( ${FC_ESTOP_BRIDGE_S:-3} * 10 ))"); do
        tail -c +$((size + 1)) "$blog" 2> /dev/null | grep -q "R3 confirmed" && { by_bridge=1; break; }
        sleep 0.1
      done
      tail -c +$((size + 1)) "$blog" 2> /dev/null | grep -q "SSH E-STOP pid=$bpid" || bridge="signalled, no receipt in bridge.log"
    elif fc_bridge_park; then bridge="parked (older bridge: no USR2 e-stop)"
    else bridge="running (park not confirmed)"; fi
  fi
  # The legs, by stack state. No fcctl stack: nothing to switch off (a foreign stack is reported, not touched).
  # Starting: stop it (up to 5 tries, 0.3 s apart, while another fcctl command holds the lock). Bridge confirmed
  # its R3 action: done. Else rosq estop, up to 3 tries 0.5 s apart, each confirmed from its own fresh list.
  prof=$(active_profile || true); run=$(active_run || true)
  if [ -z "$prof" ] || active_stale || ! _profile_ok "$prof"; then
    if foreign_stack; then legs="not touched: a robot stack fcctl did not start is running"; ok=false; fi
  else
    load_profile "$prof" > /dev/null
    if fc_alive starter; then
      # homing / loading: stop the start (stop allows it before READY; short rosq budget, no lie-down to wait for)
      for i in 1 2 3 4 5; do
        s=$(FC_ROSQ_WAIT_S=${FC_ESTOP_STOP_ROSQ_S:-2} bash "$HERE/fcctl.sh" stop 2>> "$FC_LOGS/ready.log" 8>&- | grep '^{' | tail -1)
        [[ "$s" == *"another fcctl command"* ]] || break
        sleep 0.3
      done
      if [[ "$s" == *'"ok":true'* ]]; then stack="stopped during homing"; legs="limp (stack stopped)"
      else stack="stop incomplete: $(_json_field "$s" error) $(_json_field "$s" left_running)"; legs=unknown; ok=false; fi
    elif [ -n "$by_bridge" ]; then
      stack=kept; legs="off (confirmed by the bridge: no leg controller active)"
    elif profile_alive "$run"; then
      stack=kept
      profile_env
      legs=unknown
      for i in 1 2 3; do
        # rosq estop re-lists the controllers after its switch: that fresh list is the confirmation
        q=$(rosq estop "$PROFILE_LEG_CONTROLLERS" 2>> "$FC_LOGS/ready.log")
        if _legs_down "$q"; then legs="off (confirmed: no leg controller active)"; break; fi
        legs="NOT confirmed off: $(_stand_why "$q")"
        [ -n "$(_json_field "$q" error)" ] || legs="NOT confirmed off: a leg controller still active"
        sleep 0.5
      done
      [[ "$legs" == off* ]] || ok=false
    fi
  fi
  msg="E-STOP over ssh: legs $legs; latch $latch"
  [ -z "$killed" ] || msg+="; ready/getup cancelled"
  [ "$stack" = none ] || [ "$stack" = kept ] || msg+="; stack $stack"
  [ "$bridge" = none ] || msg+="; bridge $bridge"
  fc_log "$msg"
  printf '{"ok":%s,"estop":"ssh","latch":"%s","killed":[%s],"bridge":"%s","stack":"%s","legs":"%s","elapsed":%s,"msg":"%s"}\n' \
    "$ok" "$(jesc "$latch")" "$(echo "$killed" | tr ' ' '\n' | grep . | paste -sd, -)" "$(jesc "$bridge")" \
    "$(jesc "$stack")" "$(jesc "$legs")" "$(awk -v a="$(_now)" -v b="$t0" 'BEGIN { printf "%.1f", a - b }')" "$(jesc "$msg")"
  [ "$ok" = true ]
}

# boot: run by fc-boot.service at power-on (boot/README.md). Settings: ~/fc-v1/boot.env (outside robot/, so
# stage.sh --delete keeps it): FC_BOOT_PROFILE=<profile> FC_BOOT_MODE=home|idle FC_BOOT_DELAY_S=<0-300>.
#   home: wait the delay, then 'start <profile> --confirm' = HOME THE LEGS. Precondition: robot on the stand
#         when powered on. Ends at phase "homed": never stands, never starts the bridge (that is 'ready').
#   idle: record the boot and do nothing (Ready from the UI then needs --confirm to home).
# One attempt, no retry. State: run/boot.json (shown by 'status' as "boot"), log: logs/boot.log.
_boot_state() {  # _boot_state RESULT MSG
  local j
  j=$(printf '{"t":%s,"boot_id":"%s","mode":"%s","profile":"%s","result":"%s","msg":"%s"}' \
    "$(date +%s)" "$(boot_id)" "$BOOT_MODE" "$BOOT_PROFILE" "$1" "$(jesc "$2")")
  printf '%s\n' "$j" > "$FC_RUN/boot.json.tmp" && mv "$FC_RUN/boot.json.tmp" "$FC_RUN/boot.json"
  printf '%s\n' "$j"
}
cmd_boot() {
  BOOT_PROFILE=stock BOOT_MODE=home
  local delay=15 envf=$FC_ROOT/boot.env line
  if [ -f "$envf" ]; then
    while IFS= read -r line || [ -n "$line" ]; do
      [[ "$line" =~ ^[[:space:]]*(#.*)?$ ]] && continue
      if [[ "$line" =~ ^(FC_BOOT_PROFILE|FC_BOOT_MODE|FC_BOOT_DELAY_S)=([A-Za-z0-9_]*)$ ]]; then
        case ${BASH_REMATCH[1]} in
          FC_BOOT_PROFILE) BOOT_PROFILE=${BASH_REMATCH[2]} ;;
          FC_BOOT_MODE) BOOT_MODE=${BASH_REMATCH[2]} ;;
          FC_BOOT_DELAY_S) delay=${BASH_REMATCH[2]} ;;
        esac
      else fc_log "boot.env: ignored line: $line"; fi
    done < "$envf"
  fi
  case "$BOOT_MODE" in home|idle) ;; *) _boot_state failed "bad FC_BOOT_MODE '$BOOT_MODE' (home|idle)"; return 1 ;; esac
  _profile_ok "$BOOT_PROFILE" || { _boot_state failed "unknown profile '$BOOT_PROFILE'"; return 1; }
  [[ "$delay" =~ ^[0-9]+$ ]] && [ "$delay" -le 300 ] || { _boot_state failed "bad FC_BOOT_DELAY_S '$delay' (0-300)"; return 1; }
  if [ "$BOOT_MODE" = idle ]; then _boot_state idle "boot mode idle: nothing started; Ready (with --confirm) homes"; return 0; fi
  local prev; prev=$(active_profile || true)
  if [ -n "$prev" ] && ! active_stale && _profile_ok "$prev" && ( load_profile "$prev" > /dev/null && profile_alive "$(active_run)" ); then
    _boot_state skipped "profile '$prev' already running"; return 0
  fi
  _boot_state waiting "homing $BOOT_PROFILE in $delay s (robot must be on the stand)"
  sleep "$delay"
  local temp; temp=$(vcgencmd measure_temp 2>/dev/null | sed -n "s/temp=\([0-9]*\).*/\1/p")
  if [ -n "$temp" ] && [ "$temp" -ge 80 ]; then _boot_state failed "Pi at ${temp} C: not homing"; return 1; fi
  _boot_state starting "homing $BOOT_PROFILE"
  local res; res=$(bash "$HERE/fcctl.sh" start "$BOOT_PROFILE" --confirm | grep '^{' | tail -1)
  if [[ "$res" == *'"ok":true'* ]]; then _boot_state homed "homed; press Ready in the UI (or: fcctl.sh ready) to stand and start the bridge"
  else _boot_state failed "start failed: $(_json_field "$res" error) ($(_json_field "$res" run_dir))"; return 1; fi
}

cmd_imu_test() {
  local tool=$HERE/imu_test.py
  # Require an explicit duration: with no stack running the IMU tool reads the BNO085 directly.
  [[ "${1:-}" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "usage: imu-test <seconds> [imu_test.py options]"
  if [ ! -f "$tool" ]; then echo '{"ok":false,"available":false,"error":"imu_test.py not staged"}'; return 1; fi
  local prof; prof=$(active_profile || true)
  if [ -n "$prof" ]; then load_profile "$prof"; profile_env; export FC_PROFILE=$prof FC_IMU_TOPIC=$PROFILE_IMU_TOPIC; fi
  set -- --seconds "$@"  # imu-test 60 -> imu_test.py --seconds 60
  python3 -u "$tool" "$@"
}

# i2c-recover : the guard in front of imu/i2c_recover.sh (which pulses SCL as GPIO and rebinds the I2C controller,
# with sudo). Without --check or --force it is refused while a robot stack process runs (the stack is using that
# bus for the IMU). --check changes nothing and takes no lock, and is not refused on a running stack: it reads the
# two line levels and, when both are high, does one 4-byte read of the IMU's address on the live bus.
cmd_i2c_recover() {
  local a check=false force=false
  for a in "$@"; do
    case "$a" in --check) check=true ;; --force) force=true ;; *) die "usage: i2c-recover [--check] [--force]" ;; esac
  done
  if ! $check && ! $force && pgrep -f 'ros2_control_node|persistent_session.py|ros2 launch' > /dev/null 2>&1; then
    echo '{"ok":false,"action":"refused","msg":"a robot stack is running (it holds the IMU): fcctl.sh stop first, or --force"}'
    return 1
  fi
  $check || lock
  if $check; then bash "$HERE/imu/i2c_recover.sh" --check --force; else bash "$HERE/imu/i2c_recover.sh" --force; fi
}

cmd_imu_level() {  # imu-level [check|show] [--seconds S] [--dry-run] [--legs-on]
  local mode=level legs_on="" args=() prof q
  [ "${1:-}" = check ] || [ "${1:-}" = show ] && { mode=$1; shift; }
  while [ $# -gt 0 ]; do
    case "$1" in
      --legs-on) legs_on=1; shift ;;
      --dry-run) args+=(--dry-run); shift ;;
      --seconds|--max-deg) [ $# -ge 2 ] || die "usage: imu-level [check|show] [--seconds S] [--max-deg D] [--dry-run] [--legs-on]"
        args+=("$1" "$2"); shift 2 ;;
      *) die "usage: imu-level [check|show] [--seconds S] [--max-deg D] [--dry-run] [--legs-on]" ;;
    esac
  done
  if [ "$mode" = show ]; then python3 "$HERE/imu/imu_level.py" show; return; fi
  prof=$(active_profile || true)
  # profile_alive comes from the profile script, so load the profile before asking.
  [ -n "$prof" ] && load_profile "$prof" > /dev/null && profile_alive "$(active_run)" ||
    { echo '{"ok":false,"action":"refused","error":"no robot stack running: fcctl.sh start <profile> --confirm (robot on the stand)"}'; return 1; }
  profile_env
  if [ "$mode" = level ] && [ -z "$legs_on" ]; then
    q=$(rosq controllers 2>> "$FC_LOGS/ready.log")
    _legs_down "$q" || { echo '{"ok":false,"action":"refused","error":"a leg controller is active (or the controller manager did not answer): sit the robot level on the stand with the legs off (R3 or fcctl.sh down --keep-stack), or pass --legs-on"}'; return 1; }
  fi
  FC_IMU_TOPIC=${PROFILE_IMU_TOPIC:-/imu_sensor_broadcaster/imu} python3 "$HERE/imu/imu_level.py" "$mode" ${args[@]+"${args[@]}"}
}

# Dispatch. _starter is internal (start spawns it detached). Anything else prints the header (lines 2-67) and exits 2.
case "${1:-}" in
  status) cmd_status ;;
  battery) cmd_battery ;;
  start) shift; cmd_start "$@" ;;
  _starter) shift; cmd__starter "$@" ;;
  stop) shift; cmd_stop "$@" ;;
  ready) shift; cmd_ready "$@" ;;
  getup) shift; cmd_getup "$@" ;;
  down) shift; cmd_down "$@" ;;
  estop) shift; cmd_estop "$@" ;;
  boot) cmd_boot ;;
  bridge) shift; cmd_bridge "$@" ;;
  cam) shift; cmd_cam "$@" ;;
  walk|rest) cmd_walk "$1" ;;
  imu-test) shift; cmd_imu_test "$@" ;;
  i2c-recover) shift; cmd_i2c_recover "$@" ;;
  imu-level) shift; cmd_imu_level "$@" ;;
  *) sed -n '2,67p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac

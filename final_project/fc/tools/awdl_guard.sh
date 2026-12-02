#!/bin/bash
# awdl_guard: keep the Mac's AWDL interface (awdl0) down while Pupper FC runs. Root (LaunchDaemon, see
# awdl_guard_install.sh). Logs each re-raise to /var/log/fc-awdl-guard.log.
#
# Why (Dec 1-2, 2026, robot-verified): with awdl0 up, AWDL pulled the Mac's Wi-Fi off the router channel (36)
# ~75 % of the time: 0.4 s ack gaps every 0.53 s, the bridge zeroed the walkers ~105x/min. `ifconfig awdl0 down`
# fixed it (ping 383 ms p95 -> 7 ms avg). macOS re-raises it: the system log at every checked re-raise (Dec 1
# 23:58, Dec 2 00:34, 01:00, 01:09) shows replicatord's com.apple.ApplicationService.chrono (iPhone widgets on the
# Mac) resolving the iPhone over Bonjour with "use awdl" -> mDNSResponder's AWDL trigger -> wifip2pd
# "Forcing new link state" -> awdl0 enable. Turning off System Settings > Desktop & Dock > "Use iPhone widgets"
# removes that trigger; this guard covers it and any other (AirDrop, Handoff, Universal Control).
#
# Detection: route monitor reports an interface change at once; a 1 s poll backs it up. AWDL off disables
# AirDrop / Universal Control / Sidecar; Continuity Camera over USB keeps working (verified Dec 1).
# Undo: sudo bash awdl_guard_install.sh uninstall (then sudo ifconfig awdl0 up).
LOG=/var/log/fc-awdl-guard.log
IF=awdl0
note() { echo "$(date '+%F %T') $*" >> "$LOG"; }
down_if_up() {
  if /sbin/ifconfig "$IF" 2> /dev/null | head -1 | grep -q '<UP'; then
    /sbin/ifconfig "$IF" down && note "$IF re-raised ($1): down again"
  fi
}
trap "kill 0" EXIT
note "guard start (pid $$)"
down_if_up start
# route monitor prints a block per routing/interface message; check after each one (cheap)
( /sbin/route -n monitor 2> /dev/null | while read -r line; do
    case "$line" in *RTM_IFINFO*|*"$IF"*) down_if_up event ;; esac
  done ) &
while true; do sleep 1; down_if_up poll; done

#!/usr/bin/env bash
# touch.sh off|on|status — the face screen's touch controller (Goodix GT911) on/off at runtime.
#
# Why: the GT911 shares I2C-1 with the BNO085 IMU; on Nov 25 a stuck bus froze the IMU mid-walk, so the touch
# overlays were turned off at boot. The operator wants touch for Wi-Fi setup in a new place (Nov 28, Stanford
# Visitor), so the overlays are back on and touch is switched off only while a robot stack runs:
#   fcctl.sh start -> touch.sh off (before homing: the kernel stops talking to the GT911)
#   fcctl.sh stop  -> touch.sh on  (stack fully stopped; also after `down` without --keep-stack)
# "off" unbinds the kernel driver from the GT911 (I2C address 0x5d or 0x14, driver name containing "goodix"), so
# nothing on the Pi addresses the chip while the IMU runs; "on" binds it back. Nothing is unbound if no GT911 is
# bound (overlays off, other screen): off/on then report "absent" and succeed. One JSON line on stdout.
# Env (tests): FC_SYS (default /sys), FC_SUDO (default "sudo -n"), FC_RUN (default ~/fc-v1/run).
# Root is used for one thing: `tee` into the driver's sysfs unbind / bind file ($SUDO). `on` rebinds only what the
# state file says `off` unbound, and removes the file once every bind worked; without the file it changes nothing.
# Exit: 0 done (also "absent"), 1 an unbind or bind failed (JSON ok:false), 2 usage.
set -u
SYS=${FC_SYS:-/sys}
SUDO=${FC_SUDO:-sudo -n}
RUN=${FC_RUN:-$HOME/fc-v1/run}
STATE=$RUN/touch_unbound   # "<driver dir> <device name>" lines written by off, consumed by on

emit() { printf '{"ok":%s,"touch":"%s","devices":"%s"%s}\n' "$1" "$2" "$3" "${4:+,\"error\":\"$4\"}"; }

bound() {  # bound GT911 devices: "<driver dir> <device name>"
  local dev drv
  for dev in "$SYS"/bus/i2c/devices/*-005d "$SYS"/bus/i2c/devices/*-0014; do
    [ -e "$dev/driver" ] || continue
    drv=$(cd "$dev/driver" 2>/dev/null && pwd -P) || continue
    case "$(basename "$drv" | tr 'A-Z' 'a-z')" in *goodix*) printf '%s %s\n' "$drv" "$(basename "$dev")" ;; esac
  done
}

case "${1:-}" in
  status)
    b=$(bound)
    if [ -n "$b" ]; then emit true on "$(echo "$b" | awk '{print $2}' | paste -sd, -)"
    elif [ -s "$STATE" ]; then emit true off "$(awk '{print $2}' "$STATE" | paste -sd, -)"
    else emit true absent ""; fi ;;
  off)
    b=$(bound)
    [ -n "$b" ] || { emit true "$([ -s "$STATE" ] && echo off || echo absent)" ""; exit 0; }
    mkdir -p "$RUN"; err=""
    while read -r drv dev; do
      if echo "$dev" | $SUDO tee "$drv/unbind" > /dev/null 2>&1; then
        grep -qxF "$drv $dev" "$STATE" 2>/dev/null || echo "$drv $dev" >> "$STATE"
      else err="unbind $dev failed (sudo?)"; fi
    done <<< "$b"
    left=$(bound)
    if [ -z "$left" ] && [ -z "$err" ]; then emit true off "$(awk '{print $2}' "$STATE" | paste -sd, -)"
    else emit false on "$(echo "$left" | awk '{print $2}' | paste -sd, -)" "${err:-still bound}"; exit 1; fi ;;
  on)
    [ -s "$STATE" ] || { emit true "$([ -n "$(bound)" ] && echo on || echo absent)" ""; exit 0; }
    err=""
    while read -r drv dev; do
      [ -n "$dev" ] || continue
      [ -e "$SYS/bus/i2c/devices/$dev/driver" ] && continue
      echo "$dev" | $SUDO tee "$drv/bind" > /dev/null 2>&1 || err="bind $dev failed"
    done < "$STATE"
    if [ -z "$err" ]; then rm -f "$STATE"; emit true on "$(bound | awk '{print $2}' | paste -sd, -)"
    else emit false off "" "$err"; exit 1; fi ;;
  *) echo "usage: touch.sh off|on|status" >&2; exit 2 ;;
esac

#!/usr/bin/env bash
# visitor.sh [status|accept|join] — get this Pi onto Stanford Visitor without a screen.
#
# Stanford Visitor is an open Wi-Fi with a Cisco web sign-in page: until a device presses ACCEPT on
# http://<portal>/login.html it is redirected there and has no internet (so no Tailscale either). Robot 2 has no
# working touchscreen, so this does the click from the terminal (Nov 30: worked on red, then mts and red reached
# each other on Visitor in ~8 ms).
#   status  one JSON line: radio, SSID, address, online (captive check over wlan0) or the portal URL
#   accept  if wlan0 is behind the sign-in page: POST the ACCEPT form (buttonClicked=4), then re-check
#   join    radio on, connect to the saved "Stanford Visitor" profile (wlan0), then accept
# Also run automatically by the NetworkManager hook dispatcher/90-fc-visitor whenever wlan0 comes up.
# Checks go out over wlan0 only (a cable or USB link may give internet another way). Env (tests): FC_CHECK_URL,
# FC_IFACE, FC_SSID, FC_CURL. net.sh sources this file for probe/accept (the commands below run only when executed).
# What it changes: nothing on the Pi's disk. accept sends one HTTP POST to the portal address taken from the
# redirect it was just given, with no credentials (the form has none). join may turn the radio on (sudo -n) and
# switch wlan0 to the saved Visitor profile (plain nmcli first, sudo -n if that is refused), which drops whatever
# ran over the previous Wi-Fi network. It never talks to the robot stack.
set -u
IFACE=${FC_IFACE:-wlan0}
SSID=${FC_SSID:-Stanford Visitor}
CHECK=${FC_CHECK_URL:-http://captive.apple.com/hotspot-detect.html}
CURL=${FC_CURL:-curl}

jesc() { printf '%s' "$1" | tr -d '\000-\037' | sed 's/\\/\\\\/g; s/"/\\"/g'; }
probe() {  # sets ONLINE=1, or PORTAL=<login url> when redirected; ONLINE=0 PORTAL="" = no answer
  ONLINE=0 PORTAL=""
  local body
  body=$($CURL -s -m 8 --interface "$IFACE" "$CHECK" 2>/dev/null) || return 0
  if printf '%s' "$body" | grep -q '<TITLE>Success</TITLE>'; then ONLINE=1; return 0; fi
  PORTAL=$(printf '%s' "$body" | sed -n 's/.*URL=\(http[^">]*\)".*/\1/Ip' | head -1)
}
cur_ssid() { nmcli -t -f ACTIVE,SSID dev wifi 2>/dev/null | sed -n 's/^yes://p' | head -1; }
addr() { ip -4 -o addr show "$IFACE" 2>/dev/null | awk '{print $4}' | head -1; }
status_line() {
  probe
  printf '{"ok":%s,"radio":"%s","ssid":"%s","addr":"%s","online":%s,"portal":"%s"%s}\n' "$1" \
    "$(nmcli radio wifi 2>/dev/null)" "$(jesc "$(cur_ssid)")" "$(addr)" \
    "$([ "$ONLINE" = 1 ] && echo true || echo false)" "$(jesc "$PORTAL")" "${2:+,\"msg\":\"$(jesc "$2")\"}"
}

# accept : 0 = online (already, or after the POST); 1 = no answer over the interface, or still redirected after
# one POST and a 2 s wait (no retry here; the dispatcher hook calls it again on the next up / connectivity change).
accept() {
  probe
  [ "$ONLINE" = 1 ] && { status_line true "already online"; return 0; }
  [ -n "$PORTAL" ] || { status_line false "no answer over $IFACE (not connected?)"; return 1; }
  # The page's own submitAction(): POST to switch_url if the redirect carries one, else to the login page.
  local base switch redirect
  base=${PORTAL%%\?*}
  switch=$(printf '%s' "$PORTAL" | sed -n 's/.*[?&]switch_url=\([^&]*\).*/\1/p')
  redirect=$(printf '%s' "$PORTAL" | sed -n 's/.*[?&]redirect=\([^&]*\).*/\1/p')
  $CURL -s -m 10 --interface "$IFACE" -o /dev/null -X POST "${switch:-$base}" \
    --data-urlencode "buttonClicked=4" --data-urlencode "err_flag=0" --data-urlencode "redirect_url=${redirect}" || true
  sleep 2; probe
  if [ "$ONLINE" = 1 ]; then status_line true "accepted the sign-in page"; return 0; fi
  status_line false "still behind the sign-in page after ACCEPT"; return 1
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
  case "${1:-status}" in
    status) status_line true ;;
    accept) accept ;;
    join)
      [ "$(nmcli radio wifi 2>/dev/null)" = enabled ] || sudo -n nmcli radio wifi on || { status_line false "radio off and sudo refused"; exit 1; }
      if [ "$(cur_ssid)" != "$SSID" ]; then
        nmcli connection up id "$SSID" ifname "$IFACE" > /dev/null 2>&1 || sudo -n nmcli connection up id "$SSID" ifname "$IFACE" > /dev/null 2>&1 ||
          { status_line false "could not connect to '$SSID' (in range? saved profile?)"; exit 1; }
        sleep 3
      fi
      accept ;;
    *) echo "usage: visitor.sh status|accept|join" >&2; exit 2 ;;
  esac
fi

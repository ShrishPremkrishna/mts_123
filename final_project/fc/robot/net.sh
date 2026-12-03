#!/usr/bin/env bash
# net.sh — this Pi's Wi-Fi for demo venues (runs ON the Pi from ~/fc-v1/robot/). One JSON line on stdout;
# exit 0 ok, 1 failed, 2 usage. The laptop runs it on both robots at once: fc/run.sh net ... (fc/tools/fcnet.py).
#   status                 radio, SSID, address, online or captive portal, Tailscale, saved Wi-Fi profiles + priorities
#   radio-on               turn the Wi-Fi radio on (Nov 30: red's was off in software)
#   add <ssid> [--priority N] [--open] [--replace]
#                          save a WPA network. The password is read from stdin (prompted when stdin is a terminal):
#                          never in argv, output or logs. It goes into a root-only NetworkManager keyfile
#                          (fc-<ssid>.nmconnection, 0600), so a network not in range today can be saved for tomorrow.
#                          --open: no password. --replace: delete an existing profile of that name made elsewhere first.
#   prefer <ssid>...       autoconnect order, first wins: 100, 90, 80 ... (at most 6). Any other Wi-Fi profile in
#                          50-100 (an earlier prefer) drops to 0; profiles below 50 ("preconfigured" = 10) stay.
#                          NetworkManager uses priorities only when it picks a network; it does not leave a working one.
#   join <ssid>            connect now; on Stanford Visitor also press the sign-in page's ACCEPT (visitor.sh)
#   up <ssid>...           prefer, then join the first listed network in range (no-op if already on it)
# Changes go through `sudo -n nmcli` (refused clearly without passwordless sudo). Changing networks drops this ssh
# session for a few seconds; fcnet runs join/up detached and polls. Env (tests): FC_NM_DIR, FC_JOIN_WAIT, and
# visitor.sh's FC_IFACE, FC_CHECK_URL, FC_CURL.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=visitor.sh
. "$HERE/visitor.sh"          # IFACE, SSID (Visitor's), probe, cur_ssid, addr, jesc, accept
VISITOR=$SSID
NM_DIR=${FC_NM_DIR:-/etc/NetworkManager/system-connections}
JOIN_WAIT=${FC_JOIN_WAIT:-3}
TOP=100 STEP=10 FLOOR=50      # net.sh owns autoconnect priorities FLOOR..TOP

js() { printf '"%s"' "$(jesc "$1")"; }
fail() { printf '{"ok":false,"cmd":%s,"msg":%s}\n' "$(js "$CMD")" "$(js "$1")"; exit "${2:-1}"; }
need_sudo() { sudo -n true 2> /dev/null || fail "needs passwordless sudo for NetworkManager changes (sudo -n refused)"; }
valid_ssid() {  # 1-32 bytes, no control chars, \ " \` \$, no leading/trailing space
  case "$1" in '' | ' '* | *' ' | *[\\\"\`\$]*) fail "bad SSID '$1'" 2 ;; esac
  [ "$(printf '%s' "$1" | LC_ALL=C wc -c | tr -d ' ')" -le 32 ] || fail "SSID longer than 32 bytes" 2
  [ "$(printf '%s' "$1" | LC_ALL=C tr -d '\000-\037\177')" = "$1" ] || fail "SSID has control characters" 2
}
unesc() {  # nmcli -t escapes ':' and '\'
  local bs='\' s
  s=${1//"$bs$bs"/$'\001'}; s=${s//"$bs:"/:}; s=${s//$'\001'/"$bs"}; printf '%s' "$s"
}
unhide() { local bs='\' s; s=${1//$'\001'/"$bs"}; s=${s//$'\002'/:}; printf '%s' "$s"; }
profiles() {  # uuid<TAB>priority<TAB>autoconnect<TAB>id<TAB>ssid<TAB>file, one line per saved Wi-Fi profile
  local line uuid type ac prio rest name ssid file bs='\'
  nmcli -t -f UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,FILENAME,NAME connection show 2> /dev/null |
    while IFS= read -r line; do
      line=${line//"$bs$bs"/$'\001'}; line=${line//"$bs:"/$'\002'}   # hide escaped '\' and ':' while splitting
      uuid=${line%%:*} rest=${line#*:}
      type=${rest%%:*} rest=${rest#*:}
      [ "$type" = 802-11-wireless ] || continue
      ac=${rest%%:*} rest=${rest#*:}
      prio=${rest%%:*} rest=${rest#*:}
      file=$(unhide "${rest%%:*}") name=$(unhide "${rest#*:}")
      ssid=$(unesc "$(nmcli -g 802-11-wireless.ssid connection show uuid "$uuid" < /dev/null 2> /dev/null)")
      printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$uuid" "$prio" "$ac" "$name" "$ssid" "$file"
    done
}
in_range() {  # SSIDs from the last scan, one per line (a rescan needs root; best effort)
  [ "${1:-}" = rescan ] && { sudo -n nmcli dev wifi rescan > /dev/null 2>&1 && sleep 3; }
  nmcli -t -f SSID dev wifi list 2> /dev/null | while IFS= read -r l; do [ -n "$l" ] && unesc "$l" && echo; done
}
tailscale_json() {
  local j
  j=$(tailscale status --json 2> /dev/null) || { printf '{"up":false,"ip":""}'; return; }
  printf '%s' "$j" | python3 -c 'import json,sys
try:
    d = json.load(sys.stdin); ips = [i for i in (d.get("Self") or {}).get("TailscaleIPs") or [] if "." in i]
    print(json.dumps({"up": d.get("BackendState") == "Running", "ip": ips[0] if ips else ""}), end="")
except Exception:
    print(json.dumps({"up": False, "ip": ""}), end="")' 2> /dev/null || printf '{"up":false,"ip":""}'
}
status_json() {  # $1 ok, $2 msg
  local a ip plist="" uuid prio ac name ssid file
  probe
  a=$(addr) ip=${a%%/*}
  while IFS="$(printf '\t')" read -r uuid prio ac name ssid file; do
    [ -n "$uuid" ] || continue
    plist="$plist${plist:+,}{\"id\":$(js "$name"),\"ssid\":$(js "$ssid"),\"priority\":${prio:-0},\"autoconnect\":$([ "$ac" = yes ] && echo true || echo false)}"
  done <<EOF
$(profiles)
EOF
  printf '{"ok":%s,"cmd":%s,"host":%s,"radio":%s,"iface":%s,"ssid":%s,"addr":%s,"ip":%s,"online":%s,"portal":%s,"tailscale":%s,"profiles":[%s]%s}\n' \
    "$1" "$(js "$CMD")" "$(js "$(hostname 2> /dev/null)")" "$(js "$(nmcli radio wifi 2> /dev/null)")" "$(js "$IFACE")" \
    "$(js "$(cur_ssid)")" "$(js "$a")" "$(js "$ip")" "$([ "$ONLINE" = 1 ] && echo true || echo false)" "$(js "$PORTAL")" \
    "$(tailscale_json)" "$plist" "${2:+,\"msg\":$(js "$2")}"
}
radio_on() {
  [ "$(nmcli radio wifi 2> /dev/null)" = enabled ] && return 0
  need_sudo
  sudo -n nmcli radio wifi on > /dev/null 2>&1 || fail "could not turn the Wi-Fi radio on"
  sleep "$JOIN_WAIT"
}
set_prio() {  # uuid priority
  sudo -n nmcli connection modify uuid "$1" connection.autoconnect-priority "$2" connection.autoconnect yes > /dev/null 2>&1 ||
    fail "could not set priority $2 on profile $1"
}

cmd_prefer() {  # ssid... ; sets PREFER_MISSING
  [ $# -ge 1 ] || fail "usage: net.sh prefer <ssid>..." 2
  [ $# -le $(((TOP - FLOOR) / STEP + 1)) ] || fail "at most $(((TOP - FLOOR) / STEP + 1)) networks" 2
  local s; for s in "$@"; do valid_ssid "$s"; done
  need_sudo
  local tab done_ids=" " order="" changed="" missing="" i=0 want n uuid prio ac name ssid file
  tab=$(profiles)
  for s in "$@"; do
    want=$((TOP - i * STEP)) n=0 i=$((i + 1))
    while IFS="$(printf '\t')" read -r uuid prio ac name ssid file; do
      [ -n "$uuid" ] && { [ "$ssid" = "$s" ] || [ "$name" = "$s" ]; } || continue
      case "$done_ids" in *" $uuid "*) continue ;; esac
      done_ids="$done_ids$uuid " n=$((n + 1))
      if [ "${prio:-0}" != "$want" ] || [ "$ac" != yes ]; then
        set_prio "$uuid" "$want"
        changed="$changed${changed:+,}{\"id\":$(js "$name"),\"from\":${prio:-0},\"to\":$want}"
      fi
    done <<EOF
$tab
EOF
    order="$order${order:+,}{\"ssid\":$(js "$s"),\"priority\":$want,\"profiles\":$n}"
    [ "$n" -gt 0 ] || missing="$missing${missing:+,}$(js "$s")"
  done
  while IFS="$(printf '\t')" read -r uuid prio ac name ssid file; do  # an earlier prefer's networks step down
    [ -n "$uuid" ] || continue
    case "$done_ids" in *" $uuid "*) continue ;; esac
    if [ "${prio:-0}" -ge "$FLOOR" ] && [ "${prio:-0}" -le "$TOP" ]; then
      sudo -n nmcli connection modify uuid "$uuid" connection.autoconnect-priority 0 > /dev/null 2>&1 ||
        fail "could not reset priority on profile $uuid"
      changed="$changed${changed:+,}{\"id\":$(js "$name"),\"from\":$prio,\"to\":0}"
    fi
  done <<EOF
$tab
EOF
  PREFER_MISSING=$missing
  PREFER_JSON="\"order\":[$order],\"changed\":[$changed],\"missing\":[$missing]"
}

cmd_add() {
  [ $# -ge 1 ] || fail "usage: net.sh add <ssid> [--priority N] [--open] [--replace] (password on stdin)" 2
  local s=$1 prio="" open=0 replace=0 psk=""
  shift
  while [ $# -gt 0 ]; do
    case "$1" in
      --priority) prio=${2:-}; shift 2 || fail "--priority needs a number" 2 ;;
      --open) open=1; shift ;;
      --replace) replace=1; shift ;;
      *) fail "unknown option (not echoed; the password is read from stdin, never from arguments)" 2 ;;
    esac
  done
  valid_ssid "$s"
  case "$prio" in '' | [0-9] | [0-9][0-9] | [0-9][0-9][0-9]) ;; *) fail "--priority must be 0-999" 2 ;; esac
  need_sudo
  if [ "$open" = 0 ]; then
    if [ -t 0 ]; then
      printf 'Wi-Fi password for %s: ' "$s" >&2; IFS= read -r -s psk; echo >&2
    else
      IFS= read -r psk || [ -n "$psk" ]
    fi
    case "${#psk}" in
      [8-9] | [1-5][0-9] | 6[0-3]) ;;
      64) case "$psk" in *[!0-9A-Fa-f]*) fail "a 64-character password must be hex" 2 ;; esac ;;
      *) fail "WPA password must be 8-63 characters (got ${#psk}); --open for a network without one" 2 ;;
    esac
    [ "$(printf '%s' "$psk" | LC_ALL=C tr -d '\000-\037\177')" = "$psk" ] || fail "password has control characters" 2
  fi
  local slug path uuid="" replaced=false p_uuid p_prio p_ac p_name p_ssid p_file
  slug=$(printf '%s' "$s" | LC_ALL=C tr -c 'A-Za-z0-9._-' '_')
  path="$NM_DIR/fc-$slug.nmconnection"
  while IFS="$(printf '\t')" read -r p_uuid p_prio p_ac p_name p_ssid p_file; do
    [ -n "$p_uuid" ] && [ "$p_name" = "$s" ] || continue
    if [ "$p_file" = "$path" ]; then
      uuid=$p_uuid; [ -n "$prio" ] || prio=$p_prio      # re-add keeps the uuid and an earlier prefer
    elif [ "$replace" = 1 ]; then
      sudo -n nmcli connection delete uuid "$p_uuid" > /dev/null 2>&1 || fail "could not delete the existing '$s' profile"
      replaced=true
    else
      fail "a saved profile named '$s' already exists ($p_file); to keep it just use prefer/join, or add --replace to swap in this one"
    fi
  done <<EOF
$(profiles)
EOF
  [ -n "$uuid" ] || uuid=$(cat /proc/sys/kernel/random/uuid 2> /dev/null || python3 -c 'import uuid; print(uuid.uuid4())')
  # GKeyFile string escapes: backslash, then spaces (leading/trailing ones would otherwise be trimmed)
  local bs='\' sp='\s' e_psk
  e_psk=${psk//"$bs"/"$bs$bs"}; e_psk=${e_psk// /"$sp"}
  local sec=""
  [ "$open" = 1 ] || sec=$(printf '\n[wifi-security]\nkey-mgmt=wpa-psk\npsk=%s\n' "$e_psk")
  # printf is a shell builtin: the password reaches sudo's stdin through a pipe, never an argv.
  # powersave=2: Wi-Fi power save off on this profile (on, it dropped the 1.0 s link on Dec 2; os_items.sh wifi_ps).
  printf '[connection]\nid=%s\nuuid=%s\ntype=wifi\nautoconnect=true\nautoconnect-priority=%s\n\n[wifi]\nmode=infrastructure\nssid=%s\npowersave=2\n%s\n[ipv4]\nmethod=auto\n\n[ipv6]\nmethod=auto\naddr-gen-mode=default\n' \
    "$s" "$uuid" "${prio:-0}" "$s" "$sec" |
    sudo -n sh -c 'umask 077 && cat > "$1.tmp" && chmod 600 "$1.tmp" && mv "$1.tmp" "$1"' fc-net-add "$path" ||
    fail "could not write $path"
  psk="" e_psk="" sec=""
  sudo -n nmcli connection load "$path" > /dev/null 2>&1 || fail "NetworkManager did not load $path"
  local seen=false
  in_range | grep -qxF -- "$s" && seen=true
  printf '{"ok":true,"cmd":"add","ssid":%s,"file":%s,"priority":%s,"security":%s,"replaced":%s,"in_range":%s}\n' \
    "$(js "$s")" "$(js "$path")" "${prio:-0}" "$([ "$open" = 1 ] && echo '"open"' || echo '"wpa-psk"')" "$replaced" "$seen"
}

cmd_join() {  # ssid [msg-prefix]
  local s=$1 pre=${2:-} uuid prio ac name ssid file best="" bestp=-1 msg
  valid_ssid "$s"
  radio_on
  if [ "$(cur_ssid)" != "$s" ]; then
    need_sudo
    while IFS="$(printf '\t')" read -r uuid prio ac name ssid file; do
      [ -n "$uuid" ] && { [ "$ssid" = "$s" ] || [ "$name" = "$s" ]; } || continue
      [ "${prio:-0}" -gt "$bestp" ] && best=$uuid bestp=${prio:-0}
    done <<EOF
$(profiles)
EOF
    [ -n "$best" ] || fail "${pre}no saved profile for '$s' (net.sh add '$s' first)"
    sudo -n nmcli --wait 30 connection up uuid "$best" ifname "$IFACE" > /dev/null 2>&1 ||
      { status_json false "${pre}could not connect to '$s' (in range? right password?)"; exit 1; }
    sleep "$JOIN_WAIT"
    msg="joined '$s'"
  else
    msg="already on '$s'"
  fi
  probe
  if [ "$ONLINE" != 1 ] && [ -n "$PORTAL" ]; then
    if [ "$s" = "$VISITOR" ]; then
      accept > /dev/null && msg="$msg, accepted the sign-in page" || msg="$msg, still behind the sign-in page"
    else
      msg="$msg, behind a sign-in page this script does not know (open $PORTAL on a device on '$s')"
    fi
  fi
  status_json true "$pre$msg"
}

cmd_up() {
  [ $# -ge 1 ] || fail "usage: net.sh up <ssid>..." 2
  PREFER_MISSING=""
  cmd_prefer "$@"
  local pre="" s target="" seen
  [ -z "$PREFER_MISSING" ] || pre="not saved: $PREFER_MISSING; "
  seen=$(in_range rescan)
  for s in "$@"; do
    printf '%s\n' "$seen" | grep -qxF -- "$s" && { target=$s; break; }
  done
  [ -n "$target" ] || { CMD=up; status_json false "${pre}none of the listed networks is in range"; exit 1; }
  cmd_join "$target" "$pre"
}

CMD=${1:-status}
[ $# -gt 0 ] && shift
case "$CMD" in
  status) status_json true ;;
  radio-on) radio_on; status_json true "radio $(nmcli radio wifi 2> /dev/null)" ;;
  add) cmd_add "$@" ;;
  prefer)
    cmd_prefer "$@"
    printf '{"ok":%s,"cmd":"prefer",%s}\n' "$([ -z "$PREFER_MISSING" ] && echo true || echo false)" "$PREFER_JSON"
    [ -z "$PREFER_MISSING" ] ;;
  join) [ $# -eq 1 ] || fail "usage: net.sh join <ssid>" 2; cmd_join "$1" ;;
  up) cmd_up "$@" ;;
  *) CMD=usage; fail "usage: net.sh status|radio-on|add <ssid>|prefer <ssid>...|join <ssid>|up <ssid>..." 2 ;;
esac

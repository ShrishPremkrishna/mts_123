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
#   add <ssid> --eap <user> (--domain <name> | --no-cert-check) [--ca-cert <file>|-] [--anon <id>]
#       [--eap-method peap|ttls] [--phase2 mschapv2|pap|gtc] [--priority N] [--replace]
#                          save a WPA-Enterprise (802.1X) network such as eduroam: user = sunetid@stanford.edu, the
#                          password on stdin as above, as text in the same root-only keyfile (wpa_supplicant's "hash:"
#                          form is not used: NetworkManager likely passes it on as a literal password; untested).
#                          --domain: the server's certificate must be for a name ending in <name> and signed by the
#                          system CAs, or by --ca-cert (a PEM file on the Pi, or "-" = the rest of stdin after the
#                          password line); without it a fake "eduroam" hotspot could collect the login.
#                          --no-cert-check skips that check (explicit, reported). A failed join names the certificate.
#   prefer <ssid>...       autoconnect order, first wins: 100, 90, 80 ... (at most 6). Any other Wi-Fi profile in
#                          50-100 (an earlier prefer) drops to 0; profiles below 50 ("preconfigured" = 10) stay.
#                          NetworkManager uses priorities only when it picks a network; it does not leave a working one.
#   join <ssid>            connect now; on Stanford Visitor also press the sign-in page's ACCEPT (visitor.sh)
#   up <ssid>...           prefer, then join the first listed network in range (no-op if already on it)
#   forget <ssid>          delete the profile (and CA) `add` saved for <ssid>, e.g. a personal eduroam login after use
# Changes go through `sudo -n nmcli` (refused clearly without passwordless sudo). Changing networks drops this ssh
# session for a few seconds; fcnet runs join/up detached and polls. Env (tests): FC_NM_DIR, FC_CA_DIR, FC_JOIN_WAIT, and
# visitor.sh's FC_IFACE, FC_CHECK_URL, FC_CURL.
#
# What each root step (always `sudo -n`: it fails instead of asking for a sudo password) changes on the Pi:
#   nmcli radio wifi on              the Wi-Fi radio (radio-on, join, up)
#   nmcli dev wifi rescan            nothing saved: asks for a fresh scan (up)
#   nmcli connection modify uuid     a saved profile's autoconnect and autoconnect-priority (prefer, up)
#   sh -c 'cat > file' (two places)  writes the keyfile fc-<ssid>.nmconnection (root, 0600, holds the password) and,
#                                    with --ca-cert, the CA certificate fc-<ssid>-ca.pem (root, 0644) (add)
#   nmcli connection load            makes NetworkManager read that keyfile (add)
#   nmcli connection delete uuid     removes a saved profile (add --replace, forget)
#   nmcli connection up uuid         switches wlan0 to that network NOW (join, up): the address changes and every
#                                    connection over Wi-Fi drops for seconds, the laptop's robot link included
#   rm -f                            the keyfile and CA file that add wrote (forget)
#   journalctl -u wpa_supplicant     read only: why an 802.1X join failed (join)
# It never touches the robot stack, the bridge or fcctl's state, and it does not check whether a robot is being
# driven: joining another network mid-drive cuts the link (the bridge's packet ttl then ends the motion command).
# The typed password lives only in shell variables and a pipe into the root shell, and the variables are cleared
# after the write; on disk it is in the root-only keyfile.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=visitor.sh
. "$HERE/visitor.sh"          # IFACE, SSID (Visitor's), probe, cur_ssid, addr, jesc, accept
VISITOR=$SSID
NM_DIR=${FC_NM_DIR:-/etc/NetworkManager/system-connections}
CA_DIR=${FC_CA_DIR:-/etc/NetworkManager/fc-certs}   # not in system-connections: NetworkManager parses every file there
JOIN_WAIT=${FC_JOIN_WAIT:-3}
TOP=100 STEP=10 FLOOR=50      # net.sh owns autoconnect priorities FLOOR..TOP

# js : a JSON string. fail MSG [EXIT] : the one error line {"ok":false,"cmd":..,"msg":..} and exit (default 1).
# need_sudo : called before the first change of a command, so a Pi without passwordless sudo is refused before
# anything is half done.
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

# prefer: two passes over the saved profiles. First each listed SSID gets its priority (100, 90, ...; every profile
# matching by SSID or by name). Then every profile NOT listed that sits in FLOOR..TOP drops to 0, so an earlier
# prefer does not outrank this one. A listed SSID with no saved profile is reported in "missing" (exit 1), the rest
# still applies. A failed nmcli modify ends the command at once (the changes made so far stay).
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

valid_word() {  # label value: identities and domain names; nothing in them needs keyfile escaping
  case "$2" in '' | *[!A-Za-z0-9._%+@-]*) fail "bad $1 '$2' (letters, digits and . _ % + @ - only)" 2 ;; esac
  [ "${#2}" -le 128 ] || fail "$1 longer than 128 characters" 2
}
read_secret() {  # prompt ; sets SECRET from one stdin line (hidden prompt on a terminal)
  SECRET=""
  if [ -t 0 ]; then
    printf '%s: ' "$1" >&2; IFS= read -r -s SECRET; echo >&2
  else
    IFS= read -r SECRET || [ -n "$SECRET" ]
  fi
  [ "$(printf '%s' "$SECRET" | LC_ALL=C tr -d '\000-\037\177')" = "$SECRET" ] || fail "password has control characters" 2
}
read_pem() {  # file|- ; sets PEM: certificate text only
  if [ "$1" = - ]; then
    PEM=$(head -c 65536)
  else
    [ -f "$1" ] && [ -r "$1" ] || fail "--ca-cert: no readable file $1" 2
    PEM=$(head -c 65536 "$1")
  fi
  { printf '%s\n' "$PEM" | grep -q -- '^-----BEGIN CERTIFICATE-----$' &&
    printf '%s\n' "$PEM" | grep -q -- '^-----END CERTIFICATE-----$'; } ||
    fail "--ca-cert is not a PEM certificate (-----BEGIN CERTIFICATE-----)" 2
  [ -z "$(printf '%s' "$PEM" | LC_ALL=C tr -d '\n\r -~')" ] || fail "--ca-cert has non-text bytes" 2
}

# add: validate everything (arguments, sudo, password length, certificate) before anything is written; then find an
# existing profile of that name (ours = keep its uuid and priority; someone else's = refuse, or delete it with
# --replace); write the CA file and the keyfile atomically as root; ask NetworkManager to load it. It does not
# connect: join / up does that.
cmd_add() {
  [ $# -ge 1 ] || fail "usage: net.sh add <ssid> [--priority N] [--open] [--replace] [--eap <user> ...] (password on stdin)" 2
  local s=$1 prio="" open=0 replace=0 psk="" eap="" anon="" domain="" ca="" nocert=0 method=peap phase2=mschapv2 eapopt=0
  shift
  while [ $# -gt 0 ]; do
    case "$1" in
      --priority) prio=${2:-}; shift 2 || fail "--priority needs a number" 2 ;;
      --open) open=1; shift ;;
      --replace) replace=1; shift ;;
      --eap) eap=${2:-}; shift 2 || fail "--eap needs a user name" 2 ;;
      --anon) anon=${2:-}; eapopt=1; shift 2 || fail "--anon needs an identity" 2 ;;
      --domain) domain=${2:-}; eapopt=1; shift 2 || fail "--domain needs a name" 2 ;;
      --ca-cert) ca=${2:-}; eapopt=1; shift 2 || fail "--ca-cert needs a file or -" 2 ;;
      --no-cert-check) nocert=1; eapopt=1; shift ;;
      --eap-method) method=${2:-}; eapopt=1; shift 2 || fail "--eap-method needs peap or ttls" 2 ;;
      --phase2) phase2=${2:-}; eapopt=1; shift 2 || fail "--phase2 needs mschapv2, pap or gtc" 2 ;;
      *) fail "unknown option (not echoed; the password is read from stdin, never from arguments)" 2 ;;
    esac
  done
  valid_ssid "$s"
  case "$prio" in '' | [0-9] | [0-9][0-9] | [0-9][0-9][0-9]) ;; *) fail "--priority must be 0-999" 2 ;; esac
  if [ -z "$eap" ]; then
    [ "$eapopt" = 0 ] || fail "--anon, --domain, --ca-cert, --no-cert-check, --eap-method and --phase2 need --eap <user>" 2
  else
    [ "$open" = 0 ] || fail "--open and --eap do not go together" 2
    valid_word "--eap user" "$eap"
    [ -z "$anon" ] || valid_word "--anon identity" "$anon"
    case "$method" in peap | ttls) ;; *) fail "--eap-method must be peap or ttls" 2 ;; esac
    case "$phase2" in mschapv2 | pap | gtc) ;; *) fail "--phase2 must be mschapv2, pap or gtc" 2 ;; esac
    if [ "$nocert" = 1 ]; then
      [ -z "$domain$ca" ] || fail "--no-cert-check contradicts --domain/--ca-cert" 2
    else
      [ -n "$domain" ] || fail "--eap needs --domain <server name suffix, e.g. stanford.edu> so a fake hotspot cannot collect the login (--no-cert-check skips the check)" 2
      valid_word "--domain" "$domain"
    fi
  fi
  need_sudo
  PEM=""
  if [ -n "$eap" ]; then
    read_secret "password for $eap on $s"; psk=$SECRET; SECRET=""
    [ -n "$psk" ] && [ "${#psk}" -le 256 ] || fail "802.1X password must be 1-256 characters (got ${#psk})" 2
    [ -z "$ca" ] || read_pem "$ca"
  elif [ "$open" = 0 ]; then
    read_secret "Wi-Fi password for $s"; psk=$SECRET; SECRET=""
    case "${#psk}" in
      [8-9] | [1-5][0-9] | 6[0-3]) ;;
      64) case "$psk" in *[!0-9A-Fa-f]*) fail "a 64-character password must be hex" 2 ;; esac ;;
      *) fail "WPA password must be 8-63 characters (got ${#psk}); --open for a network without one" 2 ;;
    esac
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
  local sec="" security=open cert="" capath=""
  if [ -n "$eap" ]; then
    security=wpa-eap
    if [ -n "$PEM" ]; then   # a CA certificate is public: root-owned 0644, beside (not in) system-connections
      capath="$CA_DIR/fc-$slug-ca.pem"
      printf '%s\n' "$PEM" |
        sudo -n sh -c 'umask 022 && mkdir -p "$1" && cat > "$2.tmp" && chmod 644 "$2.tmp" && mv "$2.tmp" "$2"' \
          fc-net-ca "$CA_DIR" "$capath" || fail "could not write $capath"
    fi
    sec=$'\n[wifi-security]\nkey-mgmt=wpa-eap\n\n[802-1x]\n'"eap=$method;"$'\n'"identity=$eap"$'\n'
    [ -z "$anon" ] || sec="${sec}anonymous-identity=$anon"$'\n'
    sec="${sec}phase2-auth=$phase2"$'\n'"password-flags=0"$'\n'"password=$e_psk"$'\n'
    if [ "$nocert" = 1 ]; then
      cert=off
    elif [ -n "$capath" ]; then
      sec="${sec}domain-suffix-match=$domain"$'\n'"ca-cert=$capath"$'\n'; cert="domain $domain, CA $capath"
    else
      sec="${sec}domain-suffix-match=$domain"$'\n'"system-ca-certs=true"$'\n'; cert="domain $domain, system CAs"
    fi
    sec=${sec%$'\n'}
  elif [ "$open" = 0 ]; then
    security=wpa-psk
    sec=$(printf '\n[wifi-security]\nkey-mgmt=wpa-psk\npsk=%s\n' "$e_psk")
  fi
  # printf is a shell builtin: the password reaches sudo's stdin through a pipe, never an argv.
  # powersave=2: Wi-Fi power save off on this profile (on, it dropped the 1.0 s link on Dec 2; os_items.sh wifi_ps).
  printf '[connection]\nid=%s\nuuid=%s\ntype=wifi\nautoconnect=true\nautoconnect-priority=%s\n\n[wifi]\nmode=infrastructure\nssid=%s\npowersave=2\n%s\n[ipv4]\nmethod=auto\n\n[ipv6]\nmethod=auto\naddr-gen-mode=default\n' \
    "$s" "$uuid" "${prio:-0}" "$s" "$sec" |
    sudo -n sh -c 'umask 077 && cat > "$1.tmp" && chmod 600 "$1.tmp" && mv "$1.tmp" "$1"' fc-net-add "$path" ||
    fail "could not write $path"
  psk="" e_psk="" sec=""
  sudo -n nmcli connection load "$path" > /dev/null 2>&1 || fail "NetworkManager did not load $path"
  local seen=false extra=""
  in_range | grep -qxF -- "$s" && seen=true
  [ -z "$eap" ] || extra=",\"identity\":$(js "$eap"),\"cert_check\":$(js "$cert")"
  printf '{"ok":true,"cmd":"add","ssid":%s,"file":%s,"priority":%s,"security":%s,"replaced":%s,"in_range":%s%s}\n' \
    "$(js "$s")" "$(js "$path")" "${prio:-0}" "$(js "$security")" "$replaced" "$seen" "$extra"
}

eap_why() {  # why the last 802.1X attempt failed, from wpa_supplicant's log (it logs no passwords)
  local log subj err
  log=$(sudo -n journalctl -u wpa_supplicant --since "-3min" -o cat --no-pager 2> /dev/null |
    grep -E 'CTRL-EVENT-EAP-(TLS-CERT-ERROR|PEER-CERT depth=0|FAILURE|SUCCESS)' | tail -n 20)
  [ -n "$log" ] || return 0
  subj=$(printf '%s\n' "$log" | grep 'depth=0' | tail -n 1 | sed -n "s/.*subject='\([^']*\)'.*/\1/p")
  err=$(printf '%s\n' "$log" | grep 'TLS-CERT-ERROR' | tail -n 1 | sed -n "s/.*err='\([^']*\)'.*/\1/p")
  if [ -n "$err" ]; then
    printf '; server certificate refused (%s): %s' "$err" "${subj:-subject not logged}"
  elif printf '%s\n' "$log" | tail -n 1 | grep -q 'EAP-FAILURE'; then
    printf '; certificate accepted (%s) but the server refused the user name or password' "${subj:-subject not logged}"
  fi
}

# join: radio on, then (unless already on that SSID) bring up its saved profile with the highest priority. One try,
# nmcli waits at most 30 s; a failure reports the status and exits 1 (no retry, no fallback network chosen here).
# Then the online check: behind Stanford Visitor's sign-in page it presses ACCEPT (visitor.sh); behind any other
# portal it only says so. A portal does not fail the join.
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
      { status_json false "${pre}could not connect to '$s' (in range? right password?)$(eap_why)"; exit 1; }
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

# up: prefer (always applied), one rescan (best effort, 3 s), then join the first listed SSID that is in range.
# None in range: exit 1 with the status, the priorities stay set.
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

cmd_forget() {  # ssid: delete the profile `add` saved (and its CA); other profiles of that name are left alone
  [ $# -eq 1 ] || fail "usage: net.sh forget <ssid>" 2
  local s=$1 slug path ca n=0 uuid prio ac name ssid file
  valid_ssid "$s"
  need_sudo
  slug=$(printf '%s' "$s" | LC_ALL=C tr -c 'A-Za-z0-9._-' '_')
  path="$NM_DIR/fc-$slug.nmconnection" ca="$CA_DIR/fc-$slug-ca.pem"
  sudo -n rm -f "$ca" || fail "could not remove $ca"   # first: deleting the active profile can drop this ssh session
  while IFS="$(printf '\t')" read -r uuid prio ac name ssid file; do
    [ -n "$uuid" ] && [ "$file" = "$path" ] || continue
    sudo -n nmcli connection delete uuid "$uuid" > /dev/null 2>&1 || fail "could not delete profile $uuid"
    n=$((n + 1))
  done <<EOF
$(profiles)
EOF
  sudo -n rm -f "$path" || fail "could not remove $path"
  printf '{"ok":true,"cmd":"forget","ssid":%s,"deleted":%s}\n' "$(js "$s")" "$n"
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
  forget) cmd_forget "$@" ;;
  *) CMD=usage; fail "usage: net.sh status|radio-on|add <ssid>|prefer <ssid>...|join <ssid>|up <ssid>...|forget <ssid>" 2 ;;
esac

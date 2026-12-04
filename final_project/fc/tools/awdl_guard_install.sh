#!/bin/bash
# Install / remove the awdl_guard LaunchDaemon (root, starts at boot, restarted if it exits).
#   sudo bash fc/tools/awdl_guard_install.sh            install (or reinstall) and start
#   sudo bash fc/tools/awdl_guard_install.sh uninstall  stop and remove (AWDL stays down until: sudo ifconfig awdl0 up)
#   bash fc/tools/awdl_guard_install.sh status          is it running, last log lines
set -euo pipefail
# LABEL: the launchd job name. PLIST: its definition. BIN: the root-owned copy of awdl_guard.sh that launchd runs
# (an edit to the checkout's awdl_guard.sh takes effect only after a reinstall). SRC: awdl_guard.sh beside this file.
LABEL=com.pupperfc.awdl-guard
PLIST=/Library/LaunchDaemons/$LABEL.plist
BIN=/usr/local/libexec/fc-awdl-guard.sh
SRC=$(cd "$(dirname "$0")" && pwd)/awdl_guard.sh
case "${1:-install}" in
  status)
    # read-only, needs no sudo: launchd's state for the job, the interface's flags line, the last log lines
    launchctl print system/$LABEL 2> /dev/null | grep -E 'state|pid' | head -3 || echo "not loaded"
    ifconfig awdl0 | sed -n 1p
    tail -n 5 /var/log/fc-awdl-guard.log 2> /dev/null || true ;;
  uninstall)
    [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
    launchctl bootout system/$LABEL 2> /dev/null || true
    rm -f "$PLIST" "$BIN"; echo "removed" ;;
  install)
    [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
    mkdir -p /usr/local/libexec
    install -m 755 -o root -g wheel "$SRC" "$BIN"
    # RunAtLoad: start when loaded (and at boot); KeepAlive: launchd restarts the guard if it exits
    cat > "$PLIST" << EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key><array><string>/bin/bash</string><string>$BIN</string></array>
  <key>RunAtLoad</key><true/>
  <key>KeepAlive</key><true/>
</dict></plist>
EOF
    chown root:wheel "$PLIST"; chmod 644 "$PLIST"
    # a reinstall: unload the running job first (no error if there is none), then load the new plist
    launchctl bootout system/$LABEL 2> /dev/null || true
    launchctl bootstrap system "$PLIST"
    sleep 1; launchctl print system/$LABEL | grep -E 'state' | head -1
    tail -n 2 /var/log/fc-awdl-guard.log ;;
  *) echo "usage: $0 [install|uninstall|status]"; exit 2 ;;
esac

#!/usr/bin/env bash
# Run ON the Pi (needs passwordless sudo): install the Stanford Visitor auto-accept hook and make sure the Wi-Fi
# radio is on (Nov 30: red's radio was off in software, so it never joined any saved network).
# Undo: sudo rm /etc/NetworkManager/dispatcher.d/90-fc-visitor
# Run by hand once per robot (not by stage.sh or provision.sh). Two root changes: the hook file (root:root 0755;
# NetworkManager then runs it as root on every connection event) and `nmcli radio wifi on`. Safe to run again.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
sudo -n install -o root -g root -m 0755 "$HERE/90-fc-visitor" /etc/NetworkManager/dispatcher.d/90-fc-visitor
sudo -n nmcli radio wifi on
echo '{"ok":true,"installed":"/etc/NetworkManager/dispatcher.d/90-fc-visitor","radio":"'"$(nmcli radio wifi)"'"}'

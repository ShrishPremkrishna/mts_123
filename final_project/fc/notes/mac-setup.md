# Mac changes for floor sessions (Dec 1–2, 2026)

> **Status:** Every change made to the owner's Mac for floor sessions and how to undo it, Dec 1-2, 2026. **Current**: the AWDL guard daemon was still installed and running on that Mac on Dec 3.

Everything changed on the laptop for Pupper FC, and how to undo each one. Run from `~/workspace/cs123/final_project`.

## Wi-Fi interference (AWDL)

AWDL (Apple's AirDrop / Continuity Wi-Fi link) pulled the Mac off the router channel and caused 0.4 s link stalls.
The trigger was `replicatord`, the iPhone-widgets / Live Activities sync service.

| Change | Check | Undo |
| --- | --- | --- |
| AWDL turned off: `sudo ifconfig awdl0 down` | `ifconfig awdl0` has no `UP` | `sudo ifconfig awdl0 up` (the guard below turns it off again unless you uninstall it first) |
| Guard daemon (root, starts at boot, turns AWDL off within about 80 ms): `sudo bash fc/tools/awdl_guard_install.sh` | `bash fc/tools/awdl_guard_install.sh status` | `sudo bash fc/tools/awdl_guard_install.sh uninstall`, then `sudo ifconfig awdl0 up` |
| iPhone widgets off | System Settings → Desktop & Dock → Widgets | Turn "Use iPhone widgets" back on |
| `replicatord` disabled: `launchctl disable gui/$(id -u)/com.apple.replicatord` | `launchctl print-disabled gui/$(id -u) \| grep replicat` | `launchctl enable gui/$(id -u)/com.apple.replicatord` (or log out and back in) |

While AWDL is off, AirDrop, Universal Control and Sidecar don't work. Continuity Camera over USB keeps working.
The old keep-down loop in a terminal tab is gone; the guard replaces it. Guard log: `/var/log/fc-awdl-guard.log`. Change log: `fc/runs/mac-network.log`.

## Robots (staged from the laptop)

| Change | Check | Undo |
| --- | --- | --- |
| Robot files staged (Pi clock fix): `bash fc/robot/stage.sh mts` and `… pupper-red` | `bash fc/robot/sha_check.sh <host>` prints `MATCH` | `git checkout <older commit> -- fc/robot`, restage, then `git checkout fc-v1 -- fc/robot` |

## The app

| Change | Undo |
| --- | --- |
| App running in a terminal tab: `fc/run.sh camera` | Ctrl-C in that tab |
| Live settings: `../.venv-fc/bin/python -m fc.ctl set key=value` | `fc.ctl set key=<old value>`, or restart the app (it reloads the play preset) |

Every new behaviour from tonight is a setting where `0` means off and gives the old behaviour (list in `fc/config/presets/play.json` `_note`).

## Demo day

Best fix: a USB-C Ethernet cable from the Mac to the router. With a wired link, AWDL can't affect the robots at all.

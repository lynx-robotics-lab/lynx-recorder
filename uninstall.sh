#!/usr/bin/env bash
# Removes everything install.sh installed. Never touches ~/.config/lynx-recorder or ~/LidarRecordings.
# --remove-group also deletes the lynx-recorder group (and so every membership).
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "run with sudo: sudo $0" >&2; exit 1; }

if [ -d /run/systemd/system ]; then
  systemctl list-units --plain --no-legend 'lynx-ptp4l@*' | awk '{print $1}' | xargs -r systemctl stop
fi
rm -rf /opt/lynx-recorder
rm -f /usr/local/bin/lynx-recorder /usr/libexec/lynx-recorder/lynx-rig-helper /usr/local/libexec/lynx-rig-helper \
  /usr/share/applications/lynx-recorder.desktop /usr/share/icons/hicolor/scalable/apps/lynx-recorder.svg \
  /usr/share/polkit-1/actions/com.lynxrobotics.recorder.policy /etc/polkit-1/rules.d/49-lynx-recorder.rules \
  /etc/linuxptp/lynx-ptp4l.conf /etc/systemd/system/lynx-ptp4l@.service /etc/sysctl.d/90-lynx-recorder.conf \
  /etc/polkit-1/localauthority/50-local.d/49-lynx-recorder.pkla /etc/lynx-recorder/rig-nic \
  /etc/udev/rules.d/99-lynx-sbg-latency.rules /etc/udev/rules.d/70-lynx-serial.rules /etc/security/limits.d/90-lynx-recorder.conf
command -v udevadm >/dev/null && [ -d /run/udev ] && udevadm control --reload-rules || true
rmdir /etc/lynx-recorder /usr/libexec/lynx-recorder 2>/dev/null || true
[ -d /run/systemd/system ] && systemctl daemon-reload || true
command -v update-desktop-database >/dev/null && update-desktop-database -q /usr/share/applications || true
if [ "${1:-}" = --remove-group ]; then groupdel lynx-recorder 2>/dev/null || true; fi
echo "Removed. The rig-network alias (if any) is a NetworkManager connection setting: remove it with nmcli if wanted."
echo "Kept: ~/.config/lynx-recorder, ~/LidarRecordings, the lynx-recorder group (use --remove-group)."

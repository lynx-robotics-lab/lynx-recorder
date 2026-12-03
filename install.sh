#!/usr/bin/env bash
# Lynx Recorder installer for Ubuntu 22.04 / 24.04. Run once: sudo ./install.sh [--rig-nic NIC | --no-rig]
# Builds as $SUDO_USER (rust, wheels), installs to /opt/lynx-recorder, adds the PTP helper + polkit rule. Idempotent.
set -euo pipefail

[ "$(id -u)" -eq 0 ] || { echo "run with sudo: sudo $0" >&2; exit 1; }
U="${SUDO_USER:-}"
{ [ -n "$U" ] && [ "$U" != root ]; } || { echo "run it via sudo from your user account (SUDO_USER is unset or root)" >&2; exit 1; }
UHOME="$(getent passwd "$U" | cut -d: -f6)"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OPT=/opt/lynx-recorder
BUILD="$REPO/core/target/install-build"
NIC="" ; ASK=1
while [ $# -gt 0 ]; do
  case "$1" in
    --rig-nic) NIC="${2:?--rig-nic needs a NIC name}"; shift 2 ;;
    --no-rig) ASK=0; shift ;;
    *) echo "usage: sudo $0 [--rig-nic NIC | --no-rig]" >&2; exit 2 ;;
  esac
done

as_user() { runuser -u "$U" -- env HOME="$UHOME" PATH="$UHOME/.cargo/bin:$PATH" "$@"; }
log() { printf '\n== %s\n' "$*"; }

log "1/8 apt packages"
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
pkgs=(build-essential pkg-config curl git ca-certificates linuxptp python3-venv python3-dev
  libgl1 libegl1 libfontconfig1 libdbus-1-3 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-xkb1)
# 24.04 renamed libglib2.0-0 (t64) and split polkit. Test for an installable candidate, not just a known
# name: third-party repos (ROS, Gazebo, Clearpath) can make `apt-cache show` succeed for a name with no candidate.
has_candidate() { apt-cache policy "$1" 2>/dev/null | grep -q 'Candidate: [^(]'; }
if has_candidate libglib2.0-0t64; then pkgs+=(libglib2.0-0t64); else pkgs+=(libglib2.0-0); fi
if has_candidate polkitd && has_candidate pkexec; then pkgs+=(polkitd pkexec); else pkgs+=(policykit-1); fi
apt-get install -y -qq --no-install-recommends "${pkgs[@]}"

log "2/8 rust toolchain (core/rust-toolchain.toml)"
as_user bash -c 'command -v rustup >/dev/null || curl -fsSL --proto =https https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain none -q'
as_user bash -c "cd '$REPO/core' && rustup show active-toolchain >/dev/null 2>&1 || rustup toolchain install --profile minimal >/dev/null"

log "3/8 build rigd, rig-tools and the rigpy wheel"
PYV="$(python3 -c 'import sys; print("%d%d" % sys.version_info[:2])')"
LOCK="$REPO/app/requirements-py$PYV.lock"
[ -f "$LOCK" ] || { echo "no $LOCK: Python $PYV is not supported (22.04 and 24.04 system Pythons are)" >&2; exit 1; }
as_user mkdir -p "$BUILD"
as_user bash -c "cd '$REPO/core' && cargo build --release --locked -p rigd -p rig-tools --bins --example mini_session"
[ -x "$BUILD/venv/bin/maturin" ] || { as_user python3 -m venv "$BUILD/venv"; as_user "$BUILD/venv/bin/pip" install -q maturin; }
rm -rf "$BUILD/wheels" "$BUILD/app"; as_user mkdir "$BUILD/wheels"; as_user cp -r "$REPO/app" "$BUILD/app"
as_user bash -c "cd '$REPO/core' && '$BUILD/venv/bin/maturin' build --release --compatibility linux -m rigpy/Cargo.toml -i '$BUILD/venv/bin/python' -o '$BUILD/wheels'"
as_user "$BUILD/venv/bin/pip" wheel -q --no-deps -w "$BUILD/wheels" "$BUILD/app"

log "4/8 $OPT (venv, app, binaries)"
install -o root -g root -d "$OPT/bin"
T="$REPO/core/target/release"
install -o root -g root -m 0755 "$T/rigd" "$T/rig-dump" "$T/rig-pcap2rec" "$T/examples/mini_session" "$OPT/bin/"
[ -x "$OPT/venv/bin/python" ] || python3 -m venv "$OPT/venv"
"$OPT/venv/bin/pip" install -q -r "$LOCK"
"$OPT/venv/bin/pip" install -q --no-deps --force-reinstall "$BUILD"/wheels/rigpy-*.whl "$BUILD"/wheels/lynx_recorder-*.whl

log "5/8 helper, polkit, systemd, linuxptp"
I="install -o root -g root"
$I -d -m 0755 /usr/libexec/lynx-recorder /etc/linuxptp
$I -m 0755 "$REPO/install/helper/lynx-rig-helper" /usr/libexec/lynx-recorder/lynx-rig-helper
$I -m 0644 "$REPO/install/polkit/com.lynxrobotics.recorder.policy" /usr/share/polkit-1/actions/
$I -m 0644 "$REPO/install/linuxptp/lynx-ptp4l.conf" /etc/linuxptp/lynx-ptp4l.conf
dpkg --compare-versions "$(dpkg-query -W -f='${Version}' linuxptp)" ge 4 && printf '\n# linuxptp 4.x sends PTP 2.1 by default; the Hesai and Livox take only 2.0 (3.x does not know this option)\nptp_minor_version\t0\n' >> /etc/linuxptp/lynx-ptp4l.conf
$I -m 0644 "$REPO/install/systemd/lynx-ptp4l@.service" /etc/systemd/system/lynx-ptp4l@.service
# polkit 0.105 (22.04) reads .pkla, polkit 1.x (24.04) reads .rules: install whichever the installed polkit uses.
if [ -d /etc/polkit-1/localauthority/50-local.d ]; then
  $I -m 0644 "$REPO/install/polkit/49-lynx-recorder.pkla" /etc/polkit-1/localauthority/50-local.d/
fi
if [ -d /etc/polkit-1/rules.d ]; then
  $I -m 0644 "$REPO/install/polkit/49-lynx-recorder.rules" /etc/polkit-1/rules.d/
fi
if [ -d /run/systemd/system ]; then systemctl daemon-reload; else echo "systemd is not PID 1 here: skipped daemon-reload"; fi
# FTDI serial adapters (the SBG cable) at 1 ms latency; applied now to a plugged-in one too.
$I -D -m 0644 "$REPO/install/udev/99-lynx-sbg-latency.rules" /etc/udev/rules.d/99-lynx-sbg-latency.rules
if command -v udevadm >/dev/null && [ -d /run/udev ]; then udevadm control --reload-rules && udevadm trigger --subsystem-match=usb-serial --action=add || true; fi

log "6/8 group lynx-recorder (and its real-time priority limits, for the ZED capture)"
getent group lynx-recorder >/dev/null || groupadd --system lynx-recorder
NEWGRP=; id -nG "$U" | tr ' ' '\n' | grep -qx lynx-recorder || { usermod -aG lynx-recorder "$U"; NEWGRP=1; }
$I -D -m 0644 "$REPO/install/limits/90-lynx-recorder.conf" /etc/security/limits.d/90-lynx-recorder.conf

log "7/8 launcher, desktop entry, icon"
$I -m 0755 "$REPO/install/lynx-recorder" /usr/local/bin/lynx-recorder
$I -m 0644 "$REPO/install/lynx-recorder.desktop" /usr/share/applications/lynx-recorder.desktop
$I -D -m 0644 "$REPO/docs/brand/lynx-recorder-icon.svg" /usr/share/icons/hicolor/scalable/apps/lynx-recorder.svg
command -v update-desktop-database >/dev/null && update-desktop-database -q /usr/share/applications || true
command -v gtk-update-icon-cache >/dev/null && gtk-update-icon-cache -q -t /usr/share/icons/hicolor || true

log "8/8 rig network and socket buffers"
if [ "$ASK" = 1 ] && [ -z "$NIC" ] && [ -t 0 ]; then
  ip -br -4 addr | sed 's/^/   /'
  read -r -p "NIC the lidars are plugged into (empty = skip): " NIC || true
fi
if [ -n "$NIC" ]; then
  $I -d -m 0755 /etc/lynx-recorder
  echo "$NIC" > /etc/lynx-recorder/rig-nic; chown root:root /etc/lynx-recorder/rig-nic; chmod 0644 /etc/lynx-recorder/rig-nic
  /usr/libexec/lynx-recorder/lynx-rig-helper sysctl rmem 16777216
  /usr/libexec/lynx-recorder/lynx-rig-helper net ensure "$NIC" 192.168.1.100/24
else
  echo "skipped (re-run with --rig-nic <nic>)"
fi

cat <<MSG

Installed Lynx Recorder to $OPT. Self-test: lynx-recorder --self-test
${NEWGRP:+$U was added to the 'lynx-recorder' group: log out and in again once for it (and the ZED real-time priority) to take effect.
}Start it from the application menu or with: lynx-recorder
Remove with: sudo $REPO/uninstall.sh   (your ~/.config/lynx-recorder and recordings are never touched)
MSG

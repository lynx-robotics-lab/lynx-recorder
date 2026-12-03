#!/usr/bin/env bash
# Runs INSIDE the build container (see build-deb.sh): builds rigd, rigpy and the venv, stages the package tree, runs dpkg-deb.
# The venv is built at its final path /opt/lynx-recorder/venv (venvs are not relocatable) and copied into the stage.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
: "${CODENAME:?}" "${VERSION:?}"
OPT=/opt/lynx-recorder
STAGE=/stage
SRC=/src
PKG="lynx-recorder_${VERSION}~${CODENAME}_amd64"
log() { printf '\n== %s\n' "$*"; }

log "apt build tools"
apt-get update -qq
apt-get install -y -qq --no-install-recommends build-essential pkg-config curl ca-certificates python3-venv python3-dev \
  librsvg2-bin gzip >/dev/null

log "copy the source"
mkdir -p /work
tar -C "$SRC" --exclude=./core/target --exclude=./app/.venv --exclude=./.git --exclude=./fixtures/raw --exclude=./dist \
  --exclude=__pycache__ -cf - . | tar -C /work -xf -
cd /work

log "rust toolchain + rigd, rig-tools, mini_session"
command -v rustup >/dev/null || [ -x /root/.cargo/bin/rustup ] || curl -fsSL --proto =https https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain none -q
export PATH="/root/.cargo/bin:$PATH"
( cd core && { rustup show active-toolchain >/dev/null 2>&1 || rustup toolchain install --profile minimal >/dev/null; } \
  && cargo build --release --locked -p rigd -p rig-tools --bins --example mini_session )

log "rigpy wheel and app wheel"
python3 -m venv /build-venv
/build-venv/bin/pip install -q -U pip wheel setuptools maturin
mkdir /wheels
( cd core && /build-venv/bin/maturin build --release --compatibility linux -m rigpy/Cargo.toml -i /build-venv/bin/python -o /wheels )
/build-venv/bin/pip wheel -q --no-deps -w /wheels ./app

log "venv at $OPT (pinned by the lock for this Python)"
PYV="$(python3 -c 'import sys; print("%d%d" % sys.version_info[:2])')"
LOCK="app/requirements-py$PYV.lock"
[ -f "$LOCK" ] || { echo "no $LOCK: Python $PYV is not supported" >&2; exit 1; }
install -d "$OPT/bin"
python3 -m venv "$OPT/venv"
# The whole lock, as install.sh does: `import open3d` itself imports dash, plotly and their dependencies.
"$OPT/venv/bin/pip" install -q --no-deps -r "$LOCK"
"$OPT/venv/bin/pip" install -q --no-deps /wheels/*.whl
T=core/target/release
install -m 0755 "$T/rigd" "$T/rig-dump" "$T/rig-pcap2rec" "$T/examples/mini_session" "$OPT/bin/"
strip --strip-unneeded "$OPT"/bin/* || true

log "stage the package tree"
rm -rf "$STAGE"; install -d "$STAGE/opt" "$STAGE/DEBIAN"
cp -a "$OPT" "$STAGE/opt/"
find "$STAGE/opt" -type f -name '*.so*' -perm /111 -exec chmod 0644 {} +   # shared objects need no exec bit
find "$STAGE/opt" \( -name '.git*' -o -name '.hg*' \) -type f -delete
I="install -o root -g root"
$I -D -m 0755 install/lynx-recorder "$STAGE/usr/bin/lynx-recorder"
$I -D -m 0644 install/lynx-recorder.desktop "$STAGE/usr/share/applications/lynx-recorder.desktop"
$I -D -m 0755 install/helper/lynx-rig-helper "$STAGE/usr/libexec/lynx-recorder/lynx-rig-helper"
$I -D -m 0644 install/polkit/com.lynxrobotics.recorder.policy "$STAGE/usr/share/polkit-1/actions/com.lynxrobotics.recorder.policy"
$I -D -m 0644 install/linuxptp/lynx-ptp4l.conf "$STAGE/etc/linuxptp/lynx-ptp4l.conf"
$I -D -m 0644 install/systemd/lynx-ptp4l@.service "$STAGE/usr/lib/systemd/system/lynx-ptp4l@.service"
$I -D -m 0644 install/udev/99-lynx-sbg-latency.rules "$STAGE/lib/udev/rules.d/99-lynx-sbg-latency.rules"
$I -D -m 0644 install/limits/90-lynx-recorder.conf "$STAGE/etc/security/limits.d/90-lynx-recorder.conf"
CONFFILES=(/etc/linuxptp/lynx-ptp4l.conf /etc/security/limits.d/90-lynx-recorder.conf)
case "$CODENAME" in
  jammy) # polkit 0.105 reads .pkla, not JS rules
    $I -D -m 0644 install/polkit/49-lynx-recorder.pkla "$STAGE/etc/polkit-1/localauthority/50-local.d/49-lynx-recorder.pkla"
    CONFFILES+=(/etc/polkit-1/localauthority/50-local.d/49-lynx-recorder.pkla)
    DEPS_POLKIT="policykit-1"; DEPS_GLIB="libglib2.0-0" ;;
  noble)
    printf '\n# linuxptp 4.x sends PTP 2.1 by default; the Hesai and Livox take only 2.0 (3.x does not know this option)\nptp_minor_version\t0\n' >> "$STAGE/etc/linuxptp/lynx-ptp4l.conf"
    $I -D -m 0644 install/polkit/49-lynx-recorder.rules "$STAGE/usr/share/polkit-1/rules.d/49-lynx-recorder.rules"
    DEPS_POLKIT="polkitd, pkexec"; DEPS_GLIB="libglib2.0-0t64" ;;
  *) echo "unsupported codename $CODENAME" >&2; exit 1 ;;
esac

# icons: scalable SVG plus PNGs rendered now, so every shell and icon theme finds a size
ICON=docs/brand/lynx-recorder-icon.svg
$I -D -m 0644 "$ICON" "$STAGE/usr/share/icons/hicolor/scalable/apps/lynx-recorder.svg"
for n in 16 24 32 48 64 128 256; do
  d="$STAGE/usr/share/icons/hicolor/${n}x${n}/apps"; install -d "$d"
  rsvg-convert -w "$n" -h "$n" "$ICON" -o "$d/lynx-recorder.png"; chmod 0644 "$d/lynx-recorder.png"
done

# docs and man page (lintian wants copyright, a changelog and a man page for every command)
DOC="$STAGE/usr/share/doc/lynx-recorder"; install -d "$DOC" "$STAGE/usr/share/man/man1"
printf 'Copyright %s Lynx Robotics Lab\nProprietary: all rights reserved. The bundled Python packages in /opt/lynx-recorder/venv keep their own licences.\n' "$(date +%Y)" > "$DOC/copyright"
printf 'lynx-recorder (%s~%s) %s; urgency=medium\n\n  * Release.\n\n -- Lynx Robotics Lab <noreply@lynxrobotics.invalid>  %s\n' \
  "$VERSION" "$CODENAME" "$CODENAME" "$(date -R)" | gzip -9n > "$DOC/changelog.gz"
gzip -9n < packaging/lynx-recorder.1 > "$STAGE/usr/share/man/man1/lynx-recorder.1.gz"
$I -D -m 0644 packaging/lintian-overrides "$STAGE/usr/share/lintian/overrides/lynx-recorder"
chmod 0644 "$DOC"/* "$STAGE/usr/share/man/man1/lynx-recorder.1.gz"

log "control, maintainer scripts"
LIBC="$(dpkg-query -W -f='${Version}' libc6 | sed 's/-.*//')"
DEPS="libc6 (>= $LIBC), libgcc-s1, linuxptp, $DEPS_POLKIT, python3 (>= 3.10), libgl1, libegl1, $DEPS_GLIB, libfontconfig1, libdbus-1-3, libxkbcommon-x11-0, libxcb-cursor0, libxcb-icccm4, libxcb-image0, libxcb-keysyms1, libxcb-randr0, libxcb-render-util0, libxcb-shape0, libxcb-xinerama0, libxcb-xkb1, libgomp1"
SIZE="$(du -sk --exclude=DEBIAN "$STAGE" | cut -f1)"
cat > "$STAGE/DEBIAN/control" <<CTL
Package: lynx-recorder
Version: ${VERSION}~${CODENAME}
Architecture: amd64
Maintainer: Lynx Robotics Lab <noreply@lynxrobotics.invalid>
Installed-Size: $SIZE
Section: science
Priority: optional
Depends: $DEPS
Description: record, replay and calibrate a Hesai + Livox lidar rig
 Lynx Recorder records raw, time-synced data from a Hesai Pandar40P and a
 Livox Mid-360 (with its IMU) for later SLAM and odometry work. It has a live
 fused point-cloud view, a replay viewer, Livox-to-Hesai self-calibration and a
 Sync tab that runs PTP (linuxptp) and fixes the rig network.
 .
 The recorder (rigd) is a separate process, so a recording survives a UI crash.
 The package ships a private Python environment in /opt/lynx-recorder, a small
 root helper run through polkit for PTP and network fixes, and a systemd
 template unit for ptp4l that is started by the app, never at boot.
CTL
printf '%s\n' "${CONFFILES[@]}" > "$STAGE/DEBIAN/conffiles"
for s in postinst prerm postrm; do install -m 0755 "packaging/debian/$s" "$STAGE/DEBIAN/$s"; done
( cd "$STAGE" && find . -path ./DEBIAN -prune -o -type f -print | sed 's#^\./##' | sort | xargs -d '\n' md5sum > DEBIAN/md5sums )
find "$STAGE" -type d -exec chmod 0755 {} +

log "dpkg-deb"
install -d /dist
dpkg-deb --root-owner-group -Zxz -z3 --build "$STAGE" "/dist/$PKG.deb"
chown "${HOST_UID:-0}:${HOST_GID:-0}" "/dist/$PKG.deb"
ls -l "/dist/$PKG.deb"

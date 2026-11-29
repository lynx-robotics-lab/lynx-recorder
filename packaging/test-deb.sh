#!/usr/bin/env bash
# Install, self-test, remove and purge the built .deb in a clean Ubuntu container, then run lintian on it.
# Usage: packaging/test-deb.sh <ubuntu:22.04|ubuntu:24.04>   (after packaging/build-deb.sh with the same release)
# Nothing touches this host: the deb is mounted read-only into the container.
set -euo pipefail
image="${1:?usage: $0 <ubuntu:22.04|ubuntu:24.04>}"
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "$image" in ubuntu:22.04) codename=jammy ;; ubuntu:24.04) codename=noble ;; *) echo "unsupported image: $image" >&2; exit 2 ;; esac
version="$(sed -n 's/^__version__ = "\(.*\)"$/\1/p' "$repo/app/lynx_recorder/__init__.py")"
deb="lynx-recorder_${version}~${codename}_amd64.deb"
[ -f "$repo/dist/$deb" ] || { echo "no dist/$deb: run packaging/build-deb.sh $image first" >&2; exit 1; }

docker run --rm -e DEB="$deb" -v "$repo/dist/$deb:/tmp/$deb:ro" "$image" bash -euo pipefail -c '
  export DEBIAN_FRONTEND=noninteractive
  fail() { echo "FAIL: $*" >&2; exit 1; }
  apt-get update -qq
  apt-get install -y -qq --no-install-recommends sudo >/dev/null
  cp /tmp/$DEB /root/$DEB
  useradd -m -u 2000 tester

  echo "== apt install (as sudo from tester: SUDO_USER is kept) =="
  SUDO_USER=tester apt-get install -y -qq --no-install-recommends /root/$DEB >/dev/null || fail "apt install"
  dpkg -s lynx-recorder | grep -E "^(Version|Installed-Size|Depends):"
  id -nG tester | grep -qw lynx-recorder || fail "SUDO_USER was not added to the lynx-recorder group"
  for f in /usr/bin/lynx-recorder /usr/libexec/lynx-recorder/lynx-rig-helper /opt/lynx-recorder/bin/rigd \
           /usr/share/applications/lynx-recorder.desktop /usr/share/icons/hicolor/256x256/apps/lynx-recorder.png \
           /usr/share/icons/hicolor/scalable/apps/lynx-recorder.svg /usr/share/polkit-1/actions/com.lynxrobotics.recorder.policy \
           /etc/linuxptp/lynx-ptp4l.conf /usr/lib/systemd/system/lynx-ptp4l@.service /lib/udev/rules.d/99-lynx-sbg-latency.rules /etc/security/limits.d/90-lynx-recorder.conf; do test -e $f || fail "missing $f"; done
  grep -q "exec.path\">/usr/libexec/lynx-recorder/lynx-rig-helper<" /usr/share/polkit-1/actions/com.lynxrobotics.recorder.policy || fail "policy exec.path"
  ! test -e /etc/lynx-recorder || fail "install must not create /etc/lynx-recorder or configure the NIC"
  desktop-file-validate /usr/share/applications/lynx-recorder.desktop 2>/dev/null || true

  echo "== shared libraries of Qt and open3d resolve =="
  # the libraries the app really loads: the xcb / offscreen platform plugins, the Qt modules it imports, open3d. (The wayland,
  # gtk and multimedia plugins in the wheel are optional and are not checked.)
  SP=$(echo /opt/lynx-recorder/venv/lib/python3*/site-packages)
  miss="$(ls $SP/PySide6/Qt/plugins/platforms/libqxcb.so $SP/PySide6/Qt/plugins/platforms/libqoffscreen.so \
          $SP/PySide6/Qt/plugins/xcbglintegrations/*.so $SP/PySide6/Qt/plugins/imageformats/libqsvg.so \
          $SP/PySide6/Qt/lib/libQt6{Core,Gui,Widgets,OpenGL,OpenGLWidgets,Svg,DBus,XcbQpa}.so.6 \
          $SP/PySide6/Qt{Core,Gui,Widgets,OpenGL,OpenGLWidgets,Svg}.abi3.so $SP/open3d/cpu/pybind*.so $SP/open3d/libOpen3D*.so* 2>/dev/null \
          | xargs -r ldd 2>/dev/null | grep "not found" | sort -u || true)"
  [ -z "$miss" ] || { echo "$miss"; fail "unresolved shared libraries"; }

  echo "== self-test as tester =="
  runuser -u tester -- env HOME=/home/tester lynx-recorder --self-test || fail "self-test"
  lynx-recorder --self-test >/dev/null || fail "self-test as root"
  man -w lynx-recorder >/dev/null 2>&1 || true

  echo "== remove =="
  apt-get remove -y -qq lynx-recorder >/dev/null
  for p in /opt/lynx-recorder /usr/libexec/lynx-recorder /etc/lynx-recorder /usr/bin/lynx-recorder; do ! test -e $p || fail "left after remove: $p"; done
  test -f /etc/linuxptp/lynx-ptp4l.conf || fail "conffile should survive remove"
  test -d /home/tester || fail "user data touched"

  echo "== reinstall, then purge (with an admin NIC pin) =="
  apt-get install -y -qq --no-install-recommends /root/$DEB >/dev/null
  install -d /etc/lynx-recorder && echo eth0 > /etc/lynx-recorder/rig-nic
  apt-get purge -y -qq lynx-recorder >/dev/null
  for p in /opt/lynx-recorder /usr/libexec/lynx-recorder /etc/lynx-recorder /etc/linuxptp/lynx-ptp4l.conf \
           /etc/polkit-1/localauthority/50-local.d/49-lynx-recorder.pkla /usr/share/polkit-1/rules.d/49-lynx-recorder.rules; do
    ! test -e $p || fail "left after purge: $p"; done
  ! getent group lynx-recorder >/dev/null || fail "group left after purge"
  test -d /home/tester || fail "user data touched"
  echo "== install/remove/purge OK on $(. /etc/os-release; echo $PRETTY_NAME) =="

  echo "== lintian =="
  apt-get install -y -qq --no-install-recommends lintian >/dev/null
  lintian --tag-display-limit 0 /root/$DEB > /tmp/lintian.txt 2>&1 || true
  lintian --no-override --tag-display-limit 0 /root/$DEB > /tmp/lintian-raw.txt 2>&1 || true
  echo "lintian with the shipped overrides: $(grep -c "^E:" /tmp/lintian.txt) errors, $(grep -c "^W:" /tmp/lintian.txt) warnings"
  grep -E "^[EW]:" /tmp/lintian.txt | head -30 || true
  echo "lintian without overrides (the bundled venv): $(grep -c "^E:" /tmp/lintian-raw.txt) errors, $(grep -c "^W:" /tmp/lintian-raw.txt) warnings; by tag:"
  awk '"'"'{print $1, $3}'"'"' /tmp/lintian-raw.txt | sort | uniq -c | sort -rn | head -30
'

#!/usr/bin/env bash
# Run install.sh --no-rig in a clean Ubuntu container, then the installed launcher's --self-test, then uninstall.sh.
# Usage: ci/install-in-container.sh <ubuntu:22.04|ubuntu:24.04>
# Repo is mounted read-only at /src and copied to /work. Named volumes cache cargo, rustup, pip and the build dir.
set -euo pipefail
image="${1:?usage: $0 <ubuntu:22.04|ubuntu:24.04>}"
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tag="${image//[:\/]/-}"
H=/home/builder

docker run --rm \
  -v "$repo:/src:ro" \
  -v lynx-install-cargo:$H/.cargo -v lynx-install-rustup:$H/.rustup -v lynx-install-pip:$H/.cache/pip \
  -v "lynx-install-target-$tag:/work/core/target" \
  "$image" bash -euo pipefail -c '
    export DEBIAN_FRONTEND=noninteractive
    useradd -m -u 2000 builder
    apt-get update -qq && apt-get install -y -qq --no-install-recommends sudo >/dev/null
    tar -C /src --exclude=./core/target --exclude=./app/.venv --exclude=./.git --exclude=./fixtures/raw -cf - . | tar -C /work -xf -
    chown -R builder:builder /work '$H'/.cargo '$H'/.rustup '$H'/.cache
    cd /work
    SUDO_USER=builder ./install.sh --no-rig
    echo "== self-test as builder =="
    runuser -u builder -- env HOME='$H' /usr/local/bin/lynx-recorder --self-test
    test -x /usr/libexec/lynx-recorder/lynx-rig-helper && test -f /usr/share/polkit-1/actions/com.lynxrobotics.recorder.policy
    SUDO_USER=builder ./install.sh --no-rig >/dev/null   # idempotent re-run
    ./uninstall.sh
    ! test -e /opt/lynx-recorder && ! test -e /usr/local/bin/lynx-recorder
    echo "== OK: $(. /etc/os-release; echo "$PRETTY_NAME") =="
  '

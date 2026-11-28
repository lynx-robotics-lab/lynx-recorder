#!/usr/bin/env bash
# Build the Lynx Recorder .deb for one Ubuntu release inside a clean container (so the venv matches that release's Python).
# Usage: packaging/build-deb.sh <ubuntu:22.04|ubuntu:24.04>   ->   dist/lynx-recorder_<version>~<codename>_amd64.deb
# The repo is mounted read-only; named volumes cache cargo, rustup, pip and the Rust target dir between builds.
set -euo pipefail
image="${1:?usage: $0 <ubuntu:22.04|ubuntu:24.04>}"
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "$image" in ubuntu:22.04) codename=jammy ;; ubuntu:24.04) codename=noble ;; *) echo "unsupported image: $image" >&2; exit 2 ;; esac
version="$(sed -n 's/^__version__ = "\(.*\)"$/\1/p' "$repo/app/lynx_recorder/__init__.py")"
[ -n "$version" ] || { echo "no __version__ in app/lynx_recorder/__init__.py" >&2; exit 1; }
mkdir -p "$repo/dist"

docker run --rm \
  -e CODENAME="$codename" -e VERSION="$version" -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  -v "$repo:/src:ro" -v "$repo/dist:/dist" \
  -v lynx-deb-cargo:/root/.cargo -v lynx-deb-rustup:/root/.rustup -v lynx-deb-pip:/root/.cache/pip \
  -v "lynx-deb-target-$codename:/work/core/target" \
  "$image" bash /src/packaging/make-deb.sh
ls -l "$repo/dist/lynx-recorder_${version}~${codename}_amd64.deb"

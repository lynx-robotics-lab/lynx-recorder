#!/usr/bin/env bash
# Build + test the core/ workspace in a clean Ubuntu container.
# Usage: ci/build-in-container.sh <ubuntu:22.04|ubuntu:24.04>
# Repo is mounted read-only at /src; core/ is copied to /work (container-local), so the host tree is untouched.
set -euo pipefail

image="${1:?usage: $0 <ubuntu:22.04|ubuntu:24.04>}"
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

docker run --rm \
  -v "$repo:/src:ro" \
  -v lynx-recorder-cargo-registry:/root/.cargo/registry \
  "$image" bash -euo pipefail -c '
    export DEBIAN_FRONTEND=noninteractive
    apt-get update -qq
    apt-get install -y -qq --no-install-recommends build-essential curl pkg-config ca-certificates >/dev/null
    curl -fsSL https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable >/dev/null 2>&1
    . /root/.cargo/env
    mkdir /work && cp -r /src/core/. /work/ && rm -rf /work/target
    cd /work
    echo "== $(. /etc/os-release; echo "$PRETTY_NAME") | $(rustc --version) =="
    cargo build --locked --workspace
    cargo test --locked --workspace
    echo "== OK: $(. /etc/os-release; echo "$PRETTY_NAME") | $(rustc --version) =="
  '

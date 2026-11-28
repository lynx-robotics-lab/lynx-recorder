#!/usr/bin/env bash
# Lynx Recorder dev setup: app/.venv with PySide6 + rigpy, and release builds of rigd and rig-tools.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"

PY="${PYTHON:-python3}"
[ -x app/.venv/bin/python ] || "$PY" -m venv app/.venv
VPY=app/.venv/bin/python

# PySide6 6.12 corrupts the None refcount on Python < 3.12 (docs/spikes/2026-11-25-gl-viewport.md).
if "$VPY" -c 'import sys; sys.exit(sys.version_info >= (3, 12))'; then
  PYSIDE='PySide6-Essentials>=6.8,<6.12'
else
  PYSIDE='PySide6-Essentials>=6.8'
fi
"$VPY" -m pip install -q --upgrade pip
"$VPY" -m pip install -q "$PYSIDE" numpy scipy open3d==0.19.0 pytest maturin
"$VPY" -m pip install -q --no-deps -e app

# maturin develop installs into the active virtualenv.
VIRTUAL_ENV="$REPO/app/.venv" app/.venv/bin/maturin develop --release -m core/rigpy/Cargo.toml
cargo build --release --manifest-path core/Cargo.toml -p rigd -p rig-tools

cat <<MSG

Done. Run:
  app/.venv/bin/lynx-recorder                     # the app
  app/.venv/bin/pytest app/tests                  # tests
  app/.venv/bin/python -m lynx_recorder --shots DIR   # PNG of every tab in both modes
                                                  # (needs DISPLAY; in CI: xvfb-run -a ...)
MSG

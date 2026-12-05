#!/usr/bin/env bash
# Build the rigpy wheel (abi3: one wheel for Python 3.10 and 3.12) into dist/, for Lynx Forge and other readers of
# Lynx Recorder sessions. Attach it to the GitHub release next to the debs.
# Usage: packaging/build-rigpy-wheel.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
MATURIN="${MATURIN:-$(command -v maturin || echo app/.venv/bin/maturin)}"
"$MATURIN" build --release -q -m core/rigpy/Cargo.toml -o dist --compatibility linux
ls -1 dist/rigpy-*.whl

#!/usr/bin/env bash
set -euo pipefail
PKG="$(cd "$(dirname "$0")" && pwd)"
VENV="$PKG/rbnx-build/venv"
if [ ! -x "$VENV/bin/python" ]; then uv venv --python 3.11 "$VENV"; fi
uv pip install --python "$VENV/bin/python" -r "$PKG/requirements.txt"

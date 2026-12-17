#!/usr/bin/env bash
# One SDK connection owns the arm and gripper; do not build/start a second controller.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    rm -rf "$PKG/rbnx-build"
fi
PYTHON="$PKG/rbnx-build/venv/bin/python"
if [[ ! -x "$PYTHON" ]]; then
    uv venv --python /usr/bin/python3 --system-site-packages "$PKG/rbnx-build/venv"
fi
uv pip install --python "$PYTHON" -r "$PKG/requirements.txt" "$(rbnx path robonix-api)"
RBNX_CODEGEN_PYTHON="$PYTHON" rbnx codegen -p "$PKG" --mcp
PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen" "$PYTHON" -c \
    'import piper_standard_pb2; from piper_ctl.standard_rpc import StandardArm; from piper_ctl.pick_adapter import PiperPickAdapter'
touch "$PKG/rbnx-build/.rbnx-built"

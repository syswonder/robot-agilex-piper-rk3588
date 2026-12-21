#!/usr/bin/env bash
# Run the documented Piper boot command in the deployment container.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
exec bash "$ROOT/containers/piper/run.sh" -e \
  'cd /root/workspace && python3 scripts/check_standard_deployment.py --local && python3 scripts/boot_with_grounding.py -f robonix_manifest.local.yaml'

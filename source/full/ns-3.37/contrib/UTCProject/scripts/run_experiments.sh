#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
NS3_ROOT="${NS3_ROOT:-/home/abc/ns-allinone-3.37/ns-3.37}"
SUITE="${1:-all}"
shift || true
exec python3 "$SCRIPT_DIR/run_experiments.py" \
  --suite "$SUITE" \
  --ns3-root "$NS3_ROOT" \
  --project-root "$PROJECT_ROOT" \
  "$@"

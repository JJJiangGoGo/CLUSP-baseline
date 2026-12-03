#!/bin/bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NS3_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
export CLUSP_NS3_ROOT="$NS3_ROOT"
exec python3 "$SCRIPT_DIR/utc_acceptance_gui.py"

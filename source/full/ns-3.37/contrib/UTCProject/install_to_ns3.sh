#!/usr/bin/env bash
set -euo pipefail
NS3_ROOT="${1:-/home/abc/ns-allinone-3.37/ns-3.37}"
SRC_DIR="$(cd "$(dirname "$0")" && pwd)"
TARGET="$NS3_ROOT/contrib/UTCProject"

if [[ ! -x "$NS3_ROOT/ns3" ]]; then
  echo "ERROR: ns-3 root not found: $NS3_ROOT" >&2
  exit 1
fi

mkdir -p "$TARGET" "$NS3_ROOT/scratch"
# Overlay only: preserves locally trained models/*.model and existing results/logs.
cp -a "$SRC_DIR"/. "$TARGET"/
cp "$TARGET/test/utc-sim.cc" "$NS3_ROOT/scratch/utc-sim.cc"
chmod +x "$TARGET/gui/utc_acceptance_gui.py" \
         "$TARGET/gui/launch_utc_gui.sh" \
         "$TARGET/gui/UTCProject-Acceptance.desktop" \
         "$TARGET/verify_adaptive_redundancy.sh" \
         "$TARGET/verify_dual_supercomputing_failover.sh" \

echo "Installed CLUSP simulation project to: $TARGET"
echo "Updated executable front-end: $NS3_ROOT/scratch/utc-sim.cc"
echo "Existing trained .model files/results were preserved by overlay installation."

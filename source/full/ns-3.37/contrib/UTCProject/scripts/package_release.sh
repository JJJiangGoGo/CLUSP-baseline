#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NS3_ROOT="$(cd "$ROOT/../.." && pwd)"

DATE_TAG="$(date +%Y%m%d)"
OUT="${1:-$NS3_ROOT/CLUSP_final_release_${DATE_TAG}.tar.gz}"

echo "===== CLUSP RELEASE BUILD ====="
(
    cd "$NS3_ROOT"
    ./ns3 build
)

echo
echo "===== CREATE RELEASE PACKAGE ====="

tar \
  --exclude='__pycache__' \
  --exclude='*.pyc' \
  --exclude='*.pyo' \
  --exclude='.DS_Store' \
  -czf "$OUT" \
  -C "$NS3_ROOT/contrib" \
  UTCProject

sha256sum "$OUT" > "${OUT}.sha256"

echo
echo "Package:"
echo "$OUT"

echo
echo "SHA256:"
cat "${OUT}.sha256"

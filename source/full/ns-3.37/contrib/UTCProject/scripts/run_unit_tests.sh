#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-/tmp/clusp_tests}"
mkdir -p "$BUILD_DIR"
CXX="${CXX:-g++}"
"$CXX" -std=c++17 -O0 -g -Wall -Wextra -Wpedantic -Werror \
  "$ROOT/test/dqn-scheduler-test.cc" \
  "$ROOT/model/dqn-scheduler.cpp" \
  -o "$BUILD_DIR/dqn-scheduler-test"
"$BUILD_DIR/dqn-scheduler-test"
"$CXX" -std=c++17 -O0 -g -Wall -Wextra -Wpedantic -Werror \
  "$ROOT/test/ai-interference-detector-test.cc" \
  "$ROOT/model/ai-interference-detector.cpp" \
  -o "$BUILD_DIR/ai-interference-detector-test"
"$BUILD_DIR/ai-interference-detector-test" \
  "$ROOT/models/ai_interference_mlp.model"
"$CXX" -std=c++17 -O0 -g -Wall -Wextra -Wpedantic -Werror \
  -I"$ROOT/model" \
  "$ROOT/test/security-test.cc" \
  -o "$BUILD_DIR/security-test"
"$BUILD_DIR/security-test"
python3 "$ROOT/test/test_parse_results.py"
python3 "$ROOT/test/test_experiment_matrix.py"

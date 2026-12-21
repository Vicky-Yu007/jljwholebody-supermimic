#!/usr/bin/env bash
# In-memory transport only. Never link against the actual SocketCAN implementation.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
scratch=$(mktemp -d log/feedback-diagnostics.XXXXXXXX)
trap 'rm -f "$scratch/test"; rmdir "$scratch"' EXIT
hw=src/jljwholebody_hardware
g++ -O2 -Wall -Wextra -Wpedantic -std=c++17 -I"$hw/include" \
  tools/test_feedback_diagnostics.cpp "$hw"/src/dm_motor_{manager,driver,protocol}.cpp \
  -lyaml-cpp -o "$scratch/test"
"$scratch/test" src/jljwholebody_deploy/config/motors_22000.yaml

#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
hardware="$here/../../src/jljwholebody_hardware"
g++ -std=c++17 -fPIC -O2 -I"$hardware/include" -I/usr/include/eigen3 -shared \
  "$here/mit.cc" "$hardware"/src/{dm_motor_protocol,parallel_kinematics,waist_parallel_solver,waist_parallel_yaml}.cpp \
  -lyaml-cpp -o mit.so

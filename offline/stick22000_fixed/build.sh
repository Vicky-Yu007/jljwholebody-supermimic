#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
dep="$here/../../src/jljwholebody_deploy"
hardware="$here/../../src/jljwholebody_hardware"
ort=${ORT_ROOT:-"$here/../../third_party/onnxruntime-linux-x64-1.22.0"}
g++ -O2 -std=c++17 -I"$dep/include" "$here/check_imu_record.cpp" -o check_imu_record
g++ -O2 -std=c++17 -shared -fPIC -I"$dep/include" "$here/feedback.cpp" -o libfeedback.so
g++ -O2 -std=c++17 -shared -fPIC -I"$dep/include" -I"$ort/include" "$dep/tools/stick/bridge.cpp" "$dep/src/"{supermimic_policy,wholebody_policy}.cpp -L"$ort/lib" -lonnxruntime -lyaml-cpp -o policy.so
g++ -std=c++17 -fPIC -O2 -I"$hardware/include" -I"$dep/include" -I/usr/include/eigen3 -shared \
  "$here/mit.cc" "$hardware"/src/{dm_motor_protocol,parallel_kinematics,waist_parallel_solver,waist_parallel_yaml}.cpp \
  -lyaml-cpp -o mit.so
g++ -O2 -std=c++17 -shared -fPIC -I"$dep/include" "$here/takeover.cpp" -o takeover.so

#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin:$PATH
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
case $(uname -m) in x86_64) arch=x64;; aarch64) arch=aarch64;; *) exit 2;; esac
export ONNXRUNTIME_ROOT=${ONNXRUNTIME_ROOT:-"$PWD/third_party/onnxruntime-linux-$arch-1.22.0"}
test -s "$ONNXRUNTIME_ROOT/include/onnxruntime_cxx_api.h" && test -r "$ONNXRUNTIME_ROOT/lib/libonnxruntime.so.1" || { echo "Set ONNXRUNTIME_ROOT to the C++ 1.22.0 distribution"; exit 2; }
yaml=/usr/lib/$(gcc -dumpmachine)/cmake/yaml-cpp
test -d "$yaml" || { echo "Install libyaml-cpp-dev"; exit 2; }
bash offline/stick22000_fixed/restore.sh
export MAKEFLAGS=-j${JOBS:-3}
colcon build --symlink-install --packages-up-to jljwholebody_deploy jljwholebody_joystick dm_imu \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -Dyaml-cpp_DIR="$yaml" -DCMAKE_BUILD_TYPE=Release \
  -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT" -UONNXRUNTIME_LIBRARY -UONNXRUNTIME_INCLUDE_DIR --no-warn-unused-cli

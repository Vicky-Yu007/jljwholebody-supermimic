#!/usr/bin/env bash
# No devices, no CAN. All test inputs are synthetic.
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin:$PATH ROS_LOCALHOST_ONLY=1
unset PYTHONPATH PYTHONHOME
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/log/stick_ros"
mkdir -p "$ROS_LOG_DIR"
d=src/jljwholebody_deploy
cfg="$PWD/$d/config/deploy.stick_22000.yaml"
node="$PWD/install/jljwholebody_deploy/lib/jljwholebody_deploy/jljwholebody_deploy_node"
out=$(mktemp -d "$PWD/log/preflight.XXXXXX")
echo "Logs: $out"
bash offline/stick22000_fixed/restore.sh
sha256sum --quiet -c tools/stick22000.sha256
test -x "$node"
if ldd "$node" | grep 'not found'; then exit 1; fi
/usr/bin/python3 -B tools/diagnose_startup_timing.py --driver-only
bash tools/test_feedback_diagnostics.sh
g++ -std=c++17 -O2 -I"$d/include" "$d/tools/stick/test_stick.cpp" -lyaml-cpp -o "$out/test_stick"
"$out/test_stick" "$d/config/policies/supermimic/stick_22000/profile.yaml"
/usr/bin/python3 -B "$d/tools/stick/test_input.py"
"$node" --ros-args -p validate_config_only:=true -p "config_path:=$cfg" 2>&1 | tee "$out/node.log"
grep -q 'PASS 22000 offline:' "$out/node.log"
grep -q 'hardware was not opened' "$out/node.log"
/usr/bin/python3 -B tools/test_bad_stick.py "$node" "$cfg" "$out"
/usr/bin/python3 -B tools/test_stick_inputs.py "$node" "$cfg" "$out"
echo 'PASS stick 22000 offline preflight. No robot or physical gamepad tested.'

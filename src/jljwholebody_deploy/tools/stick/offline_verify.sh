#!/usr/bin/env bash
# Always validate a temporary configuration, never invoke a hardware launch file.
set -eo pipefail
dir=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$dir/../../../.." && pwd)
bundle=$(realpath "$1")
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
source "$repo/install/setup.bash"
pkg="$repo/src/jljwholebody_deploy"
bin="$repo/install/jljwholebody_deploy/lib/jljwholebody_deploy/jljwholebody_deploy_node"
test -x "$bin"
cp -ar "$pkg/config" "$tmp/config"
cp -r "$bundle" "$tmp/config/policies/supermimic/verified_stick"
sed -i -e 's|policies/supermimic/bundle|policies/supermimic/verified_stick|' -e 's/enable_on_start: true/enable_on_start: false/' -e 's/shadow_mode: false/shadow_mode: true/g' "$tmp/config/deploy.yaml"
export ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$tmp/log"
"$bin" --ros-args -p validate_config_only:=true -p "config_path:=$tmp/config/deploy.yaml" 2>&1 | tee "$tmp/check.log"
grep -q 'verified_stick' "$tmp/check.log"
grep -q 'hardware was not opened' "$tmp/check.log"
g++ -std=c++17 -O2 -I"$pkg/include" "$dir/test_stick.cpp" -lyaml-cpp -o "$tmp/test_stick"
"$tmp/test_stick" "$bundle/profile.yaml"
PYTHONPATH="$repo/src/jljwholebody_joystick:$PYTHONPATH" /usr/bin/python3 "$dir/test_input.py"

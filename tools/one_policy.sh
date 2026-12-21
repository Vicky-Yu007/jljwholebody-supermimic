#!/usr/bin/env bash
# Separate entry point. Never start a controller just by choosing a profile.
set -eo pipefail
umask 077
cd -P -- "$(dirname -- "$0")/.."
export PATH=/usr/bin:/bin:$PATH ROS_LOCALHOST_ONLY=1
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/log/one_policy_ros"
mkdir -p "$ROS_LOG_DIR"
exec /usr/bin/python3 -B -u tools/one_policy.py "$@"

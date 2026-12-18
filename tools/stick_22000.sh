#!/usr/bin/env bash
# Default and --check can never start device nodes.
set -eo pipefail
cd "$(dirname "$0")/.."
case "${1:---check}" in
  --check) exec bash tools/check_stick.sh ;;
  --launch-check|--live) mode=$1 ;;
  *) echo 'Use --check, --launch-check or --live /dev/input/... /dev/dm_imu' >&2; exit 2 ;;
esac
export PATH=/usr/bin:/bin:$PATH ROS_LOCALHOST_ONLY=1
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/log/stick_ros"
mkdir -p "$ROS_LOG_DIR"
cfg="$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml"
for pkg in jljwholebody_deploy jljwholebody_hardware jljwholebody_joystick dm_imu; do
  [[ "$(ros2 pkg prefix "$pkg")" == "$PWD/install/$pkg" ]] || { echo "Wrong overlay: $pkg" >&2; exit 1; }
done
args=(ros2 launch jljwholebody_deploy deploy.launch.py "config_path:=$cfg")
if [[ $mode == --launch-check ]]; then
  log=$(mktemp "$PWD/log/stick-launch.XXXXXX")
  "${args[@]}" validate_config_only:=true use_imu:=false use_joystick:=false stick_22000_live:=false 2>&1 | tee "$log"
  grep -q 'PASS 22000 offline:' "$log"
  grep -q 'hardware was not opened' "$log"
  ! grep -Eq 'process has died|\[ERROR\]|\[FATAL\]' "$log" || exit 1
  exit 0
fi
[[ $# == 3 && -t 0 && "$2" == /dev/input/* && "$3" == /dev/* && -c "$2" && -r "$2" && -c "$3" && -r "$3" && -w "$3" ]] ||
  { echo 'Live requires an attended terminal and verified joystick and IMU device paths.' >&2; exit 2; }
for i in 0 1 2 3; do
  ip link show "vcan$i" | grep -Eq '<([^>]*,)?UP(,|>)' || { echo "Check vcan$i" >&2; exit 1; }
done
bash tools/check_stick.sh
bash tools/stick_22000.sh --launch-check
echo 'LIVE enables motors on startup. Confirm fall arrest, E-stop, calibration, CAN routing, firmware MIT ranges, and no competing controller.'
read -r -p 'Type LIVE-22000 only after the on-site checks: ' reply
[[ $reply == LIVE-22000 ]] || exit 2
exec "${args[@]}" use_imu:=true use_joystick:=true "joystick_device_path:=$2" "imu_port:=$3" stick_22000_live:=true validate_config_only:=false

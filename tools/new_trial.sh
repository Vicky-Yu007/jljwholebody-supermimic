#!/usr/bin/env bash
# Create a private folder for one attended run. Never open a device or start a node.
set -eo pipefail
umask 077
if [[ $# != 4 ]]; then
  echo '用法  bash tools/new_trial.sh 手柄路径 IMU路径 机器人网卡 LinkX地址' >&2
  exit 2
fi
cd -- "$(dirname -- "$0")/.."
root=$(pwd -P)
joy=$1
imu=$2
net=$3
link=$4
domain=$(printenv ROS_DOMAIN_ID || echo 0)
[[ "$domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] && (( 10#$domain <= 232 )) || { echo '检查 ROS_DOMAIN_ID。' >&2; exit 1; }
[[ -r /opt/ros/humble/setup.bash && -r install/setup.bash ]] || {
  echo '请先完成 ROS 2 Humble 安装和本仓库构建。' >&2; exit 1;
}
[[ "$joy" == /dev/input/* && -c "$joy" && -r "$joy" ]] || {
  echo '检查手柄路径与读取权限。' >&2; exit 1;
}
[[ "$imu" == /dev/* && -c "$imu" && -r "$imu" && -w "$imu" && ! "$imu" -ef "$joy" ]] || {
  echo '检查 IMU 路径与读写权限。' >&2; exit 1;
}
[[ "$net" =~ ^[a-zA-Z0-9_.:-]+$ && "$net" != lo ]] || { echo '检查机器人专用网卡。' >&2; exit 1; }
ip link show dev "$net" >/dev/null
/usr/bin/python3 - "$link" <<'PY'
import ipaddress
import sys
try:
    addr = ipaddress.IPv4Address(sys.argv[1])
    if addr.is_loopback or addr.is_multicast or addr.is_unspecified or addr.is_reserved:
        raise ValueError
except ValueError:
    sys.exit("请核实 LinkX 的 IPv4 地址。")
PY
parent="$HOME/jlj-tests"
mkdir -p -- "$parent"
[[ -O "$parent" && ! -L "$parent" && -z "$(find "$parent" -maxdepth 0 -perm /022 -print)" ]] || {
  echo "请使用自己所有、其他用户不可写的普通目录 $parent。" >&2; exit 1;
}
trial=$(mktemp -d "$parent/22000_$(date +%Y%m%d_%H%M%S)_XXXXXX")
git rev-parse HEAD > "$trial/commit.txt"
git status --short > "$trial/git-status.txt"
cp src/jljwholebody_deploy/config/{deploy.stick_22000.yaml,motors_22000.yaml} "$trial/"
{
  printf 'cd -- %q || return 1\n' "$root"
  echo 'source /opt/ros/humble/setup.bash || return 1'
  echo 'source install/setup.bash || return 1'
  printf 'export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=%q\n' "$domain"
  printf 'export R=%q JOY=%q IMU=%q NET=%q LINK=%q\n' "$trial" "$joy" "$imu" "$net" "$link"
  echo 'echo "本轮数据目录 $R"'
} > "$trial/session.bash"
cp "$trial/session.bash" "$trial/.current"
mv -fT "$trial/.current" "$parent/current.bash"
echo "本轮数据目录 $trial"
echo '请在 A、B、C 各执行 source "$HOME/jlj-tests/current.bash" 并核对目录相同。'

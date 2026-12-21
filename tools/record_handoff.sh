#!/usr/bin/env bash
# Passive ROS 2 logger. No robot launch, replay or control commands.
set -eo pipefail
umask 077
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
if [[ $# != 1 || -z "$1" || ! -d "$1" ]]; then
  echo '用法  bash tools/record_handoff.sh "$R"  （传入已建好的本轮目录）' >&2
  exit 1
fi
trial=$(cd -- "$1" && pwd -P)
bag="$trial/bag"
joy_topic=/joy
target=danc
if [[ -e "$trial/selected_joy_topic" ]]; then
  read -r joy_topic < "$trial/selected_joy_topic"
  [[ "$joy_topic" =~ ^/jlj_one_(loco|stick22000)_[0-9a-f]{16}/joy$ ]] || {
    echo '本轮手柄话题格式异常，停止录包。' >&2
    exit 1
  }
  if [[ "$joy_topic" == /jlj_one_loco_* ]]; then target=loco; fi
fi
echo "手柄话题 $joy_topic，提取 fixed → $target"
for item in "$bag" "$trial/recorder.log" "$trial/bag-info.txt"; do
  if [[ -e "$item" || -L "$item" ]]; then
    echo "拒绝覆盖已有记录 $item，请为下一轮建新目录。" >&2
    exit 1
  fi
done
[[ -r "$here/handoff_qos.yaml" && -r "$here/extract_handoff.py" ]] || {
  echo '录制器缺少 QoS 或提取文件。' >&2
  exit 1
}
export PATH=/usr/bin:/bin:$PATH ROS_LOCALHOST_ONLY=1
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B -c 'import rclpy.serialization, sensor_msgs.msg, std_msgs.msg, rcl_interfaces.msg'
echo "本轮录包 $bag"
echo '等 Recording...，实机启动后核对 8 个订阅。不要按空格。安全退出实机后在此按一次 Ctrl+C 自动提取。'
# The foreground recorder receives SIGINT and closes sqlite3. Keep the parent
# shell and tee alive until rosbag2 has flushed metadata and all messages.
trap ':' INT
rc=0
ros2 bag record -s sqlite3 --storage-preset-profile resilient \
  --qos-profile-overrides-path "$here/handoff_qos.yaml" -o "$bag" \
  "$joy_topic" /imu/data /imu/status /deploy/joint_states /deploy/mode /deploy/status /deploy/errors /rosout \
  2>&1 | tee -i "$trial/recorder.log" || rc=$?
trap - INT
if [[ ! -s "$bag/metadata.yaml" ]]; then
  echo "录包未正常封包。保留 $trial 下的所有文件，不要覆盖或在原件上修复。" >&2
  exit 1
fi
if ! ros2 bag info "$bag" 2>&1 | tee "$trial/bag-info.txt"; then
  echo "无法核对元数据。保留 $trial 下的所有原始文件。" >&2
  exit 1
fi
result=0
/usr/bin/python3 -B "$here/extract_handoff.py" "$bag" || result=$?
case $result in
  0) echo "已完成窗口提取，请核对各 switch_* 目录的 summary.txt 和原包。";;
  2) echo "未观测到相邻的 fixed → $target。请检查 all_events.csv 和 live.log。" >&2;;
  3) echo '窗口存在缺失或异常。请查看 summary.txt，保留原包。' >&2;;
  *) echo '自动提取出错。保留原包，排查后可单独重新提取。' >&2;;
esac
if [[ $rc != 0 && $rc != 130 ]]; then
  echo "录制程序异常退出 ($rc)，请保留并核对 $trial 中的原始数据。" >&2
  exit 1
fi
exit "$result"

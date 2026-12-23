# JLJ 全身机器人 · SuperMimic 手柄版 22000 步

默认分支已包含模型、参考动作、控制配置和检测工具。每轮只选一套策略，换策略前须停机、确认失能并新建一轮。

| 启动时选择 | 进入固定站姿 | 从 fixed 切入 | 终端 C 确认 | 行走 |
|---|---|---|---|---|
| `stick22000` | A + LT | **RB + X** | `mode=danc`、`danc_shadow=false` | 左杆前推直走，回中收步 |
| `loco` 原行走 | A + LT | **A + RB** | `mode=loco`、`shadow=false` | 左杆前后和横移，右杆转向 |

**真机接管尚未验收。** 肩部受阻、任何轴反馈异常或量程未确认时禁止使能。现场须有独立防跌支撑、硬件急停和监护人。失稳时执行现场急停规程，松杆、A + LB 和 Ctrl+C 都不能替代急停。

## 1. 首次安装和离线检查

使用 Ubuntu 22.04 x86-64、ROS 2 Humble、系统 Python 3 和 Bash。退出 Conda，断开电机动力。使用新目录，任一步失败先停止。

```bash
(
set -eo pipefail
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y acl git build-essential cmake curl iproute2 iputils-ping kmod procps psmisc tcpdump \
  python3-colcon-common-extensions python3-evdev python3-yaml python3-rosdep \
  libboost-dev libeigen3-dev libyaml-cpp-dev ros-humble-hardware-interface \
  ros-humble-ros2bag ros-humble-rosbag2-transport ros-humble-rosbag2-storage-default-plugins \
  ros-humble-rclpy ros-humble-ros2topic
git clone https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000"
cd "$HOME/jlj-stick-22000"
git log -1 --oneline
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src/serial src/dm_imu src/jljwholebody_hardware \
  src/jljwholebody_joystick src/jljwholebody_deploy --ignore-src -y --skip-keys=ament_python --rosdistro humble
bash tools/setup_ort.sh
)
```

首次安装和更新代码后都要构建。脚本自动恢复并校验权重。两个入口均须正常退出，确认看到 `hardware was not opened`。

```bash
(
set -eo pipefail
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
bash tools/build_stick.sh
bash src/jljwholebody_bringup/scripts/build_cannelloni.sh
bash tools/check22000.sh --self-test
bash tools/check22000.sh --check-build
bash tools/one_policy.sh --check stick22000
bash tools/one_policy.sh --check loco
)
```

## 2. 每轮先检查 IMU、29 轴和手柄

工装承重，驱动失能，隔离动力，保留通信供电。关闭其他控制器、网桥进程和输入节点。专用网卡使用 `192.168.1.158`，LinkX 使用 `192.168.1.157`。按所选的 [手柄版电机表](src/jljwholebody_deploy/config/motors_22000.yaml) 或 [原行走电机表](src/jljwholebody_hardware/config/dm_motor_whole_body.yaml) 核对通道、ID、零位、方向和固件 MIT 量程。

**终端 A** 查设备，按输出填写手柄、DM-L1 串口和专用网卡。重新插拔后重新检查权限。

```bash
cd "$HOME/jlj-stick-22000" || exit
ls -l /dev/input/by-id/*event-joystick
ls -l /dev/serial/by-id/
ip -br addr
```

```bash
JOY='/dev/input/by-id/请替换为实际手柄-event-joystick'
IMU='/dev/serial/by-id/请替换为实际DM-L1设备名'
NET='请替换为专用网卡名'
[[ -c "$IMU" && -c "$JOY" && -r "$JOY" ]] || exit
if [[ ! -r "$IMU" || ! -w "$IMU" ]]; then
  sudo setfacl -m "u:$(id -un):rw" "$(readlink -e -- "$IMU")" || exit
fi
bash tools/check22000.sh
```

1. 仅用工装按提示从中立前倾约 3°、保持、回中，再向机器人自身右侧倾约 3°、保持、回中。两轮均须显示“方向一致”。可用 `bash tools/check22000.sh --free-imu` 单独复测方向。不要重复修正姿态 XY。
2. 回中锁定工装，确认驱动失能、仅通信供电、无其他控制器后输入 `CAN`。核对 `summary.txt` 和 `motors.csv`，29 轴各收到 10 次失能回复，`no_reply`、`unexpected`、`ge10` 全为零。跳过、失败或抓包不完整均须停止。
3. 左肩 yaw 在 `vcan0`，请求 ID `0x03`，预期反馈 `0x13`。查看 `left_shoulder_yaw.csv` 和 `matched.csv`。静态往返时间不能代替运行时反馈年龄。

**终端 A** 检查通过后新建本轮目录，启动手柄。

```bash
bash tools/new_trial.sh "$JOY" "$IMU" "$NET" 192.168.1.157 || exit
source "$HOME/jlj-tests/current.bash" || exit
ros2 run jljwholebody_joystick joystick_node --ros-args -p "device_path:=$JOY"
```

**终端 B** 单独启动 IMU。

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 run dm_imu dm_imu_node --ros-args -p "port:=$IMU" -p baud:=921600
```

**终端 C** 核对两个话题各只有一个发布者。机身水平静止，松开按键，双杆回中。

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 topic info /joy
ros2 topic info /imu/data
ros2 run jljwholebody_deploy jljwholebody_deploy_node --ros-args \
  -p "config_path:=$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml" \
  -p stick_inputs_only:=true -p stick_22000_live:=false
```

看到 `PASS neutral gamepad and upright IMU` 后，在 C 运行 `ros2 topic echo /joy --full-length`。前推时 `axes[1]` 为负，LT 对应 `axes[4]`，A、X、LB、RB 依次对应 `buttons[0]、[2]、[4]、[5]`。核对回中后，在 C、A、B 分别按 Ctrl+C，确认独立输入节点均已退出。

## 3. 现场启动，按 A → B → C → A 执行

仅在上述检查通过、现场负责人确认防跌和急停就绪后继续。**确认启动会使能电机。**

### A · 启动网桥，选择策略后停在确认提示

```bash
source "$HOME/jlj-tests/current.bash" || exit
set -o pipefail
(
  set -eo pipefail
  ip route get "$LINK" | grep -F "dev $NET "
  for i in 0 1 2 3; do
    if test -e "/tmp/cannelloni_vcan$i.pid"; then echo "请先核实旧网桥 PID 文件"; exit 1; fi
  done
  if ss -H -lun | grep -E ':1400[0-3][[:space:]]'; then echo "网桥端口已占用"; exit 1; fi
  CANNELLONI_BIN="$PWD/third_party/cannelloni/build/cannelloni" \
    ETHERNET_INTERFACE="$NET" bash src/jljwholebody_bringup/scripts/start_can_bridge.sh "$LINK" 14000 50
  sleep 1  # 等网桥后台进程写入 PID 并绑定端口
  for i in 0 1 2 3; do
    ip -details link show dev "vcan$i"
    ps -p "$(cat "/tmp/cannelloni_vcan$i.pid")" -o pid,args
  done
  /usr/bin/python3 -IB tools/bench22000/check_can.py
) 2>&1 | tee "$R/bridge.log"
```

确认网桥脚本成功退出且显示 `PASS 主机侧四路网桥检查`，四路 vcan 均为 UP、MTU 72，分别对应 UDP 14000–14003。网桥运行不代表电机有回复。下面输入 `stick22000` 或 `loco`，等到现场确认提示就停下。

```bash
read -r -p '本轮策略（stick22000 或 loco）> ' POLICY
bash tools/one_policy.sh --live "$POLICY" "$JOY" "$IMU" "$R" 2>&1 | tee -i "$R/live.log"
```

### B · 开始录包，等到 Recording...

```bash
source "$HOME/jlj-tests/current.bash" || exit
test -s "$R/selected_joy_topic" || exit
bash tools/record_handoff.sh "$R"
```

### C · 保持状态监视

```bash
source "$HOME/jlj-tests/current.bash" || exit
PYTHONUNBUFFERED=1 ros2 topic echo /deploy/status std_msgs/msg/String --full-length | tee -i "$R/status.log"
```

### 回到 A · 现场确认

确认三处目录相同、B 正在录制、C 正在等待、工装已承重、运动范围无人、机身水平静止、双杆回中且所有按键已松开。按所选策略输入 `LIVE-22000` 或 `LIVE-LOCO`。保持工装承重。确认 B 已订阅 8 个话题，C 持续显示 `mode=passive`、`faults=0`，手柄、IMU 和 29 轴反馈持续正常。出现中止、超时或异常摆动时停止试验。

## 4. 切换、行走和停机

1. **进入 fixed**。回中，按 A + LT 后松开，确认 `mode=fixed` 并等满 5 秒。双脚贴地承重、姿态和反馈稳定后，按页首表格切入本轮策略。
2. **SuperMimic 首轮只站立**。按 RB + X 后松开，保持回中。接管过渡 1 秒，重点观察前 2 秒。站满 30 秒后停机核对数据，下一轮从第 2 节开始。
3. **行走轮次**。等 `stick_phase=ready` 再前推，松杆回中后留足收步距离。等 `ready_stopped` 再前推，无需重复按 RB + X。原行走仅用 A + RB 切入。
4. **正常停机**。松杆站稳，让工装承重。按 A + LB 回到弱支撑 `passive`，在 A 按 Ctrl+C 并现场确认失能，再停止 C。最后在 B 按一次 Ctrl+C，等录包封包并自动提取切换前后各 2 秒。仅关闭本轮网桥进程。

切入手柄版前，最近 0.5 秒内每一拍都需要 29 轴反馈有效、反馈年龄不超过 10 ms，且关节解算成功。若出现 `Stay in fixed: require 500 ms`，请检查日志中的轴名和通信情况。持续缺反馈时按现场规程停机。

**异常处理**　RB + X 后仍在 fixed 时，查看 `Stay in fixed`，核对 IMU 方向一致性、数据年龄 ≤40 ms、总倾角约 5° 以内和角速度模长 ≤0.25 rad/s。方向证据不足也会阻止切入。不要摇晃机器人强行切入。

运行时任一轴反馈年龄超过 **10 ms** 即中止手柄策略，当拍不发指令。`mode=stick_stop` 表示策略已退出，不会自动复走。保姿失败可能退回弱支撑并跌倒，须按现场规程保护、停机并保存日志。

**终端 A** 在已确认驱动失能、动力隔离、部署程序退出和录包封包后，保持网线连接，核对并关闭本轮四路网桥。进程或 PID 不匹配时停止，勿按旧 PID 或进程名批量清理。

```bash
(
  set -eo pipefail
  source "$HOME/jlj-tests/current.bash"
  /usr/bin/python3 -IB tools/bench22000/check_can.py
  for i in 0 1 2 3; do
    f="/tmp/cannelloni_vcan$i.pid"
    [[ -f "$f" && -O "$f" && ! -L "$f" && "$f" -nt "$R/session.bash" ]] || exit 1
    pid=$(cat "$f")
    [[ "$pid" =~ ^[1-9][0-9]*$ && "$pid" -gt 1 ]] || exit 1
    [[ "/proc/$pid/exe" -ef "$PWD/third_party/cannelloni/build/cannelloni" ]] || exit 1
    kill -TERM "$pid"
    for t in {1..30}; do test -d "/proc/$pid" || break; sleep 0.1; done
    [[ ! -d "/proc/$pid" && -f "$f" && ! -L "$f" && "$(cat "$f")" == "$pid" ]] || exit 1
    rm -- "$f"
  done
)
```

**终端 B** 核对本轮数据。保留整个目录，包含 `live.log`、`status.log`、原始包和各次切换记录。

```bash
echo "$R"
find "$R" -name summary.txt -print -exec cat {} +
bash tools/check22000.sh --analyze-log "$R/live.log"
```

反馈超时先查 `oldest` 和 `age_ms`。若 `at_snapshot_ms` 已超限，核对收帧、网桥和线束。若加上 `after_snapshot_ms` 才超限，检查计算和调度耗时。分析命令返回 2 表示匹配到反馈或保姿记录，返回 0 仅表示未匹配。

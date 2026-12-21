# JLJ 全身机器人 · SuperMimic 手柄版 22000 步

直接克隆默认分支即可取得模型、参考动作、控制配置和检测工具。使用 Ubuntu 22.04 x86-64、ROS 2 Humble、系统 Python 3 和 ONNX Runtime CPU 1.22.0。先退出 Conda。

**只查 IMU 和电机通信**，完成 [1 克隆](#install) 和 [2 无使能检测](#bench22000) 即可。**现场试机**还需完成 [3 构建](#build)、[4 输入检查](#inputs)、[5 三终端启动](#live)、[6 手柄操作](#gamepad) 和 [7 停机与录包](#finish)。

| 终端 A 选择 | 固定站姿 | 切换组合键 | 终端 C 确认 | 操作 |
|---|---|---|---|---|
| `stick22000` | A + LT | **RB + X** | `mode=danc`、`danc_shadow=false` | 左杆前推直走，回中收步 |
| `loco` | A + LT | **A + RB** | `mode=loco`、`shadow=false` | 左杆前后、横移，右杆转向 |

每轮只选一套策略。换策略须先结束本轮、核实失能，再新建试验。**本版已做离线仿真，尚未完成真机接管验收。** 独立防跌支撑、硬件急停和现场监护必须就绪。失稳、振荡、脚底打滑或反馈中断时，立即执行现场急停和防跌规程。松杆、A + LB 和 Ctrl+C 都不能替代急停。

<a name="install"></a>

## 1. 克隆仓库

在已安装 ROS 2 Humble 的主机上执行。已有 Git 可跳过前两行。下文使用同一个新目录。

```bash
sudo apt-get update
sudo apt-get install -y git
```

```bash
test ! -e "$HOME/jlj-stick-22000" || { echo "请换新目录"; exit 1; }
git clone https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000" || exit
cd "$HOME/jlj-stick-22000" || exit
git log -1 --oneline
```

<a name="bench22000"></a>

## 2. 无使能检测 · 一个终端

先断开电机动力并让工装承重。断电接线，关闭部署、手柄、IMU、录包回放和其他 CAN 程序，确认其他控制机已退出。只需一台 DM-IMU-L1 和 LinkX 网桥，无需手柄或 ONNX。

<details>
<summary>新克隆后先构建检测工具，已完成第 3 节可跳过</summary>

```bash
(
set -eo pipefail
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-colcon-common-extensions python3-yaml \
  iproute2 kmod procps psmisc tcpdump libboost-dev ros-humble-ament-cmake \
  ros-humble-rclcpp ros-humble-rclpy ros-humble-geometry-msgs ros-humble-sensor-msgs \
  ros-humble-std-msgs ros-humble-tf2
colcon build --symlink-install --packages-up-to dm_imu \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
bash src/jljwholebody_bringup/scripts/build_cannelloni.sh
bash tools/check22000.sh --self-test
bash tools/check22000.sh --check-build
)
```

`--self-test` 应显示 `OK`，`--check-build` 应显示 `PASS`。这两条命令均不访问设备。

</details>

确认用户有 IMU 串口权限，设备以 921600 波特率输出约 1000 Hz 的数据。专用网卡使用 `192.168.1.158`，LinkX 使用 `192.168.1.157`，UDP 14000–14003。脚本不修改网卡地址和路由。在仓库根目录以普通用户执行，不自动回答提示。

```bash
bash tools/check22000.sh
```

1. **IMU**　按提示用工装依次前倾、向机器人自身右侧倾约 3°，每轮从中立开始并回中。两轮都要显示“方向一致”。修正后的角度增量、去程陀螺积分、比力估角应为正，回程积分应为负。静止读数不能验证方向，检查不涵盖偏航或传感器安装部位。无法安全调整时选 `s` 跳过，`q` 退出。跳过不计为通过。
2. **CAN**　锁定支撑，确认驱动已失能、通信电源可用且无法产生驱动力。条件不满足就退出。核对路由后按提示输入 `CAN`，脚本抓包并逐轴主动查询状态，只在需要时请求 sudo。它不发运动、使能、失能、清错或写参数命令。
3. **结果**　打开本次打印目录的 `summary.txt`。两轮 IMU 均须方向一致，29 轴各有 10 次失能回复，`motors.csv` 中 `no_reply`、`unexpected`、`ge10` 均为零。检查失败、跳过或抓包不完整时停止。静态往返通过仍需核对运行时反馈。

左肩 yaw 在 `vcan0`，电机 ID `0x03`，反馈 ID `0x13`。右肩同 ID 在 `vcan1`。查看 `left_shoulder_yaw.csv` 的 `response_ms`、`wire_ms` 和 `link`，与同路肩 pitch、roll 和肘对照。`matched.csv` 将应用往返拆成主机发出前、网卡往返和主机收到后三段。网卡已收而应用慢，查主机调度和隧道。网卡有请求但无回包，查网桥过滤、总线、接线和 ID。未回、配对异常或慢回不能直接归因到电机。

**已有控制日志时**，在仓库根目录用下面的命令离线分析 `~/jlj-tests/22000_*/live.log` 中最近修改的一份。核对打印出的路径，也可把 `latest` 换为指定文件。此命令不访问设备。

```bash
bash tools/check22000.sh --analyze-log latest
```

- `at_snapshot_ms` 已超过 10 ms 时，先查最旧轴的回包、拒帧和控制线程轮询。若同期同路其他轴有回复，优先对照该轴的 `rx_id` 与拒帧原因。
- 取样时尚未超时，算上 `after_snapshot_ms` 才越过阈值时，再查控制线程调度与处理耗时。旧日志未写轴名就无法定位到具体电机。
- 500 Hz 下相邻轮询起点通常相隔约 2 ms。`poll_gap_ms` 是最近的间隔，`max_poll_gap_8_ms` 是最近至多 8 个间隔的峰值，`poll_snapshot_ms` 是本轮从开始到完成取样的耗时。长间隔提示主机负载或调度问题，不能据此认定网桥损坏。
- 命中反馈保护记录返回 `2`，未命中返回 `0`。这只表示日志检索结果。控制器检查的是上次有效反馈距今的时间，和静态请求往返是两种测量。

<a name="build"></a>

## 3. 首次完整构建与离线预检 · 终端 A

断开电机动力，在仓库根目录分段执行。任一步失败先停止。首次使用 rosdep 且系统未初始化时，先在安装依赖后执行一次 `sudo rosdep init`。

```bash
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake curl iproute2 iputils-ping kmod procps psmisc tcpdump \
  python3-colcon-common-extensions python3-evdev python3-yaml python3-rosdep \
  libboost-dev libeigen3-dev libyaml-cpp-dev ros-humble-hardware-interface \
  ros-humble-ros2bag ros-humble-rosbag2-transport ros-humble-rosbag2-storage-default-plugins \
  ros-humble-rclpy ros-humble-ros2topic
```

```bash
rosdep update
rosdep install --from-paths src/serial src/dm_imu src/jljwholebody_hardware \
  src/jljwholebody_joystick src/jljwholebody_deploy --ignore-src -y --skip-keys=ament_python --rosdistro humble
```

首次安装运行库时执行以下命令。离线安装可在命令末追加官方 Linux x64 1.22.0 压缩包的绝对路径。已有同版本时跳过，外部目录用 `ONNXRUNTIME_ROOT` 指定。

```bash
bash tools/setup_ort.sh
```

更新代码后重新构建。脚本自动合并并校验权重分卷。

```bash
(
set -eo pipefail
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
/usr/bin/python3 tools/test_extract_handoff.py
bash tools/build_stick.sh
bash src/jljwholebody_bringup/scripts/build_cannelloni.sh
bash tools/check22000.sh --self-test
bash tools/check22000.sh --check-build
bash tools/one_policy.sh --check loco
bash tools/one_policy.sh --check stick22000
)
```

应看到自测 `OK`、`PASS stick 22000 offline preflight`、`2300 frames at 50 Hz`、`hardware was not opened`，两个入口正常退出。离线检查不启动电机。另见 [MuJoCo 与 Viser](offline/stick22000_fixed/README.md) 和 [接管力矩复验](offline/stick22000_fixed/README.incident.md)。

<a name="inputs"></a>

## 4. 每轮先检查输入 · 电机动力保持断开

按所选策略的 [22000 电机表](src/jljwholebody_deploy/config/motors_22000.yaml) 或 [loco 电机表](src/jljwholebody_hardware/config/dm_motor_whole_body.yaml) 核对 29 轴型号、CAN 通道、ID、方向、零位和固件 MIT 量程。额定力矩不能替代编码量程。

- 22000 的四个踝电机速度编码为 ±10 rad/s、力矩 ±40 N·m，腰部并联电机力矩 ±30 N·m。肩 yaw 的速度编码为 ±20 rad/s，loco 为 ±10 rad/s，力矩均为 ±28 N·m。
- 确认 IMU 的安装位置、轴向和角速度单位。手柄版按 DM-L1 配置转换姿态 XY，保留陀螺仪原值。若上游已修正，禁止重复翻转。驱动在本节启动时会向指定串口发送配置命令。

### A · 建立本轮目录，单开手柄

```bash
cd "$HOME/jlj-stick-22000" || exit
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ls -l /dev/input/by-id/*event-joystick
ls -l /dev/serial/by-id/
test ! -e /dev/dm_imu || ls -l /dev/dm_imu
ros2 node list
pgrep -af 'jljwholebody_deploy_node|ros2_control_node|controller_manager|dm_imu_node|joystick_node|cannelloni' || true
ip -br addr
df -h "$HOME"
```

排除其他控制器、重复节点和设备占用。将以下变量替换为实际设备和专用网卡。`/dev/dm_imu` 是实验室别名，缺失时填已核实的串口路径。

```bash
JOY='/dev/input/by-id/请换成实际手柄-event-joystick'
IMU='/dev/dm_imu'
NET='enp8s0'
LINK='192.168.1.157'
bash tools/new_trial.sh "$JOY" "$IMU" "$NET" "$LINK"
```

确认打印了**新**的本轮数据目录，再继续。后面 A、B、C 加载 `current.bash` 后显示的目录必须相同。

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 run jljwholebody_joystick joystick_node --ros-args -p "device_path:=$JOY"
```

### B · 单开 IMU

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 run dm_imu dm_imu_node --ros-args -p "port:=$IMU" -p baud:=921600
```

### C · 检查发布者、回中与方向

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 topic info /joy
ros2 topic info /imu/data
```

两者都应只有一个可信发布者。机身保持水平静止，松开所有按键，两杆回中。

```bash
ros2 run jljwholebody_deploy jljwholebody_deploy_node --ros-args \
  -p "config_path:=$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml" \
  -p stick_inputs_only:=true -p stick_22000_live:=false
```

看到 `PASS neutral gamepad and upright IMU` 且程序正常退出后，逐条执行以下命令，每条用 Ctrl+C 结束。核对前推时 `axes[1]` 为负，LT 是 `axes[4]`，A、X、LB、RB 对应 `buttons[0]、[2]、[4]、[5]`。无动力状态下验证组合键、混按、断线与回中。

```bash
ros2 topic echo /joy --full-length
```

```bash
ros2 topic echo /imu/data --qos-reliability best_effort
```

**A、B 各按一次 Ctrl+C** 关闭单独启动的手柄和 IMU。C 再检查，两个话题都应消失或无发布者。

```bash
ros2 topic info /joy
ros2 topic info /imu/data
ros2 node list
```

<a name="live"></a>

## 5. 现场启动 · A 等待 → B 录包 → C 监视 → A 确认

只使用 [单策略启动器](tools/one_policy.sh)。完成前面的检查、核实 29 轴反馈和现场保护后，经现场负责人同意再继续。分段执行，勿并行启动其他控制器。

### A · 核对网桥

```bash
source "$HOME/jlj-tests/current.bash" || exit
modprobe -n vcan
ip route get "$LINK"
for f in /tmp/cannelloni_vcan{0..3}.pid; do
  if test -f "$f"; then echo "$f"; ps -p "$(cat "$f")" -o pid,args; fi
done
sudo ss -lunp | grep -E ':1400[0-3]([[:space:]]|$)'
```

确认路由使用专用网卡。首次启动时端口应空闲。启动脚本可能按旧 PID 文件停止进程，发现旧网桥、PID 不符或端口冲突时先停下处理。

```bash
set -o pipefail
(
  set -eo pipefail
  ip route get "$LINK" | grep -F "dev $NET "
  CANNELLONI_BIN="$PWD/third_party/cannelloni/build/cannelloni" \
    ETHERNET_INTERFACE="$NET" bash src/jljwholebody_bringup/scripts/start_can_bridge.sh "$LINK" 14000 50
  for i in 0 1 2 3; do
    ip -details link show dev "vcan$i"
    ps -p "$(cat "/tmp/cannelloni_vcan$i.pid")" -o pid,args
  done
  sudo ss -lunp | grep -E ':1400[0-3]([[:space:]]|$)'
) 2>&1 | tee "$R/bridge.log"
```

确认 `vcan0–3` 都为 UP、MTU 72，四个进程分别对应 LinkX UDP 14000–14003。网桥存活不能证明电机有回复。

### A · 选策略，停在确认提示

```bash
source "$HOME/jlj-tests/current.bash" || exit
set -o pipefail
read -r -p '本轮策略（loco 或 stick22000）> ' POLICY
bash tools/one_policy.sh --live "$POLICY" "$JOY" "$IMU" "$R" 2>&1 | tee -i "$R/live.log"
```

手柄版输入 `stick22000`。**看到 `LIVE-22000` 提示先等待**。选原行走时输入 `loco`，停在 `LIVE-LOCO` 提示。选错就取消并新建一轮。

### B · 录包，等到 `Recording...`

```bash
source "$HOME/jlj-tests/current.bash" || exit
test -s "$R/selected_joy_topic" || { echo '先等 A 显示确认提示'; exit 1; }
cat "$R/selected_joy_topic"
bash tools/record_handoff.sh "$R"
```

确认手柄话题与 A 所选策略相符。保持录制，不按空格。录制失败时不要在 A 确认。

### C · 监视状态

```bash
source "$HOME/jlj-tests/current.bash" || exit
PYTHONUNBUFFERED=1 ros2 topic echo /deploy/status std_msgs/msg/String --full-length | tee -i "$R/status.log"
```

控制节点尚未启动时没有输出是正常的。保持窗口打开。

### 回到 A · 现场确认后才使能

核对三处目录相同、B 正在录制、C 正在等待。确认工装能承重、急停可用、运动范围无人，机身水平静止、摇杆回中、按键全松。现场负责人批准后，在 A 手动输入当前提示的 `LIVE-22000` 或 `LIVE-LOCO`。**通过输入检查后程序会尝试使能电机，初始 `passive` 支撑弱。**

- **A** 自动启动手柄和 IMU。22000 版最多等待 15 秒，要求连续 0.5 秒输入合格，并逐轴复核。出现 `STICK_ABORT`、`stale` 或异常摆动时中止。
- **B** 确认 `All requested topics are subscribed` 或 8 个话题都已订阅。外部录包以 B 为准。
- **C** 确认持续收到 `mode=passive`、`faults=0`，手柄、IMU 和全部电机反馈正常更新。任何一项不满足都不要按键切换。

<a name="gamepad"></a>

## 6. 手柄操作

每次只按一组组合键，随后完全松开。先让两杆回中，按 **A + LT**（LT ≥ 0.5）。看到 `mode=fixed` 后等满 **5 秒**。确认双脚贴地承重、机身静止、反馈持续正常。

### SuperMimic 手柄版

| 操作 | 看终端 C |
|---|---|
| 回中，按 **RB + X**，松开 | `mode=danc`、`danc_shadow=false`。同一行的 `shadow=true` 属于 loco |
| 继续回中 | **1 秒**平滑接管，前 **2 秒**重点观察腰、踝和俯仰。约 5 秒后且连续 25 帧稳定回中才可能出现 `stick_phase=ready` |
| 后续获准的行走轮次，左杆前推并保持 | `joy_cmd` 首项达到 0.35 后起步，进入 `walk`。只支持直走 |
| 松杆回中并保持 | 低于 0.15 请求收步，可能经过 `stop_queued → braking → stopped`。等到 `ready_stopped` |
| 再次前推 | `restart_transfer` 约 2 秒后进入 `walk`，无需再按 RB + X |

**首轮只接管并回中站立 30 秒，不推杆。** 按第 7 节结束并核对数据，再从第 4 节新建行走轮次。正常起步看 `ready`，无需每次等 30 秒。松杆后还会前进，重新起步可能后调。预留前后和两侧空间，勿在脚底悬空、坡面或吊具提起机身时推杆。

双踝侧倾补偿在切换后的前 10 ms 保持初始权重，60 ms 内退完。腿腰支撑偏置在 160 ms 内退完。**保留 1 秒接管，不套用 loco 的 0.05 秒。** [离线对照与局限](offline/stick22000_fixed/README.incident.md) 包括踝角、力矩突变及速度反馈量程。

### 原行走 loco

仅当本轮选择 `loco` 时，在 fixed 稳定后按 **A + RB**，松开并确认 `mode=loco`、`shadow=false`、`faults=0`。双杆回中请求零速度。两种模式的行走组合键互斥，按另一套键不能停步。

<a name="finish"></a>

## 7. 正常停机 · A → C → B

1. **A** 松杆、等站稳，让支撑装置承重。按 **A + LB** 进入弱支撑 `passive`，再按 Ctrl+C。按现场规程逐轴核实失能后再撤支撑。`passive` 本身仍可能有电机输出。
2. **C** 控制程序安全退出后按 Ctrl+C，保留 `status.log`。
3. **B** 最后按一次 Ctrl+C，等封包、`ros2 bag info` 和自动提取完成。勿直接关闭窗口。后台网桥需要另行核对和关闭，仅处理本轮进程。

<a name="data"></a>

### B · 核对切换前后各 2 秒并保存数据

```bash
echo "$R"
find "$R" -name summary.txt -print -exec cat {} +
grep -E 'Mode transition:|Stay in fixed|Center the stick|feedback older|blocked|ERROR|FATAL' "$R/live.log" | tail -40
(umask 077 && test -d "$R" && test ! -e "$R.tar.gz" &&
  tar -czf "$R.tar.gz" -C "$(dirname "$R")" "$(basename "$R")" &&
  tar -tzf "$R.tar.gz" >/dev/null && echo "已保存 $R.tar.gz")
```

在 `$R/handoff_*/` 中查看 `all_events.csv` 和各 `switch_*/summary.txt`。`joints.csv` 记录约 100 Hz 的逻辑关节反馈，`imu.csv`、`joy.csv` 和 `events.csv` 记录姿态、手柄和事件。零点取 `/deploy/mode` 从 `fixed` 跳到 `danc` 或 `loco` 的录包接收时间，无法精确还原 500 Hz 电机指令时刻。

退出码 `2` 表示没有有效切换，`3` 表示窗口不完整，`1` 表示出错。保留整个本轮目录和未封包的数据库文件。录包和设备信息仅私下交接。需要重提取已封包的单文件 SQLite3 时执行以下命令，勿在控制实机时回放。

```bash
cd "$HOME/jlj-stick-22000" || exit
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B tools/extract_handoff.py "$R/bag"
```

## 常见中止原因

| 现象 | 处理 |
|---|---|
| 按 RB + X 仍是 fixed | 查看 `Stay in fixed`。核对 IMU 数据年龄 ≤40 ms、倾角约 5° 以内、角速度 ≤0.25 rad/s。方向冲突或运动数据不足时先离线排查，勿摇晃机器人强行通过 |
| `standing` 或 `stopped` 不就绪 | 保持回中，查看 `stick_gate`。检查倾角、角速度、关节速度和支撑。过早松杆可能取消起步 |
| `Stick feedback older than 10 ms` | 按现场规程中止。记录 `oldest`、`bus`、`age_ms`、`at_snapshot_ms` 和 `after_snapshot_ms`。`stick_feedback_ms` 仅为腿部最短反馈年龄，不能排除单轴超时 |
| `motor startup blocked`、`STICK_ABORT` | 查看首个 `reason` 和 `axis_index`。输入检查失败可能发生在发出该轴命令之前。`disable: no feedback received` 不能确认失能 |
| `Wrong overlay` | 新开终端，退出 Conda，重新构建本仓库，勿复制旧 build/install |

动力隔离后查看本轮日志。不要放宽阈值或跳过缺少反馈的电机。

```bash
source "$HOME/jlj-tests/current.bash" || exit
bash tools/check22000.sh --analyze-log "$R/live.log"
grep -E 'STICK_WAIT|STICK_ABORT|Enable failed|failed to disable|warmup incomplete' "$R/live.log"
```

<details>
<summary>可选离线诊断，不接入真实设备</summary>

在已构建的仓库根目录运行。第一项检查模拟回包和手柄超时，第二项只检查普通 CAN 与 CAN FD 驱动收发。

```bash
# 在已构建的仓库根目录运行。不启动真实手柄、IMU 或电机节点。
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
/usr/bin/python3 -B tools/diagnose_startup_timing.py
```

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B tools/diagnose_startup_timing.py --driver-only
```

</details>

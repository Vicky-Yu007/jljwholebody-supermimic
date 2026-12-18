# JLJ 全身机器人 · SuperMimic 手柄版 22000 步

**当前交接分支为 `feature/stick-22000-handoff`。只验证过离线软件和 MuJoCo，尚未通过实机验收。** 支持左杆前推直走、松杆收步、停稳后再起步。没有转向、后退或连续调速。

**交接请发[这个分支](https://github.com/Vicky-Yu007/jljwholebody-supermimic/tree/feature/stick-22000-handoff)，不要只发仓库首页。** 第 4 节有完整的手柄操作表。确认进入 `fixed` 和确认 SuperMimic 准许起步是两次独立的等待。

第一次拿到仓库先做第 1 节。只看仿真请读[离线回放和 Viser](offline/stick22000_fixed/README.md)。现场由熟悉该机的操作员核对第 2 节，满足条件后才进入第 3 节。**不要直接调用默认 launch、旧版 20000 步脚本或改 YAML 解除保护。** [原项目说明](README.legacy.md)保留了旧策略和调试方法，使用的配置不同。

## 1. 从空目录构建和预检

验证环境为 Ubuntu 22.04 x86-64、ROS 2 Humble、系统 Python 3 与 ONNX Runtime CPU 1.22.0。先安装 ROS 2 Humble 并配置其软件源。以下命令用 Bash，在未加载其他机器人工作区的终端执行，先退出 Conda。无需训练服务器、GPU、实体手柄或机器人。本分支自带 ONNX、六份权重分卷、目标帧和控制配置。实机运行无需另取训练权重 `.pt`、参考 `.npz` 或 MuJoCo 模型。

```bash
sudo apt-get update
sudo apt-get install -y git
git clone --single-branch --branch feature/stick-22000-handoff \
  https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000"
cd "$HOME/jlj-stick-22000"
git rev-parse HEAD
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake curl iproute2 iputils-ping kmod procps \
  python3-colcon-common-extensions python3-evdev python3-yaml python3-rosdep \
  libboost-dev libeigen3-dev libyaml-cpp-dev ros-humble-hardware-interface
rosdep update
rosdep install --from-paths src/serial src/dm_imu src/jljwholebody_hardware \
  src/jljwholebody_joystick src/jljwholebody_deploy --ignore-src -y --skip-keys=ament_python --rosdistro humble
bash tools/setup_ort.sh
bash tools/build_stick.sh
bash src/jljwholebody_bringup/scripts/build_cannelloni.sh
bash tools/stick_22000.sh --check
bash tools/stick_22000.sh --launch-check
(cd offline/stick22000_fixed && python3 report_handoff.py)
```

每条命令成功后再继续。已装依赖可跳过安装。首次使用 rosdep 且提示未初始化时，先运行 `sudo rosdep init`。ORT 只需安装一次，断网可用 `bash tools/setup_ort.sh /绝对路径/onnxruntime-linux-x64-1.22.0.tgz`，同样会检查 SHA-256。已有相同发行包可改用 `export ONNXRUNTIME_ROOT=/绝对路径/onnxruntime-linux-x64-1.22.0`。ARM64 尚未验证，不能装 x64 包。

- 构建自动合并六份权重并检查四件套。发现已有文件内容不同会中止。请在干净目录重新检出，勿混用旧版文件。
- `--check` 核对配置、29 轴映射、并联反馈、手柄输入、接管补偿、再次起停和异常处理。末尾应见 `PASS stick 22000 offline preflight`。合成输入有一项故意等待 15 秒以测试拒绝使能。
- `--launch-check` 通过实际 ROS launch 加载节点。核对 `stick_22000`、`2300 frames at 50 Hz`、`shadow=true`、`hardware was not opened` 和进程正常退出。另一个 490 维 ONNX 属于保留的 loco。手柄策略为 930 维历史、680 维参考、29 维输出。
- 最后一行只复核仓库内的三份结果表，应为 44/44、44/44、18/18。[重新计算闭环仿真](offline/stick22000_fixed/README.md)另需实验室的模型和初态。任何失败都先保留 `log/preflight.*`、`log/stick-launch.*` 和提交号，不要带故障试机。

## 2. 到实验室后先核对，不使能电机

1. 确保机器人有独立防跌支撑、硬件急停和现场监护。先断开电机动力，按实验室流程验证急停。确认没有旧 deploy、真实 bringup、ros2_control 或其他进程占用总线、手柄和 IMU。
2. 按[电机配置](src/jljwholebody_deploy/config/motors_22000.yaml)逐轴核对型号、CAN 通道、ID、方向、零位和固件 MIT 编码范围。尤其确认四个 4340 踝电机的配置为速度 ±10 rad/s、力矩 ±40 N·m，腰部并联电机 MIT 力矩为 ±30 N·m。**额定或峰值力矩不能证明固件编码量程相同。** 量程不符会改变指令和反馈，未核实时不要使能。
3. 确认两脚着地时的机身水平、IMU 安装方向、角速度单位和轴符号。用 `ls -l /dev/input/by-id/*event-joystick` 和 `ls -l /dev/serial/by-id/` 核对设备身份和权限。`/dev/dm_imu` 是实验室别名，[示例 udev 规则](src/dm_imu/config/99-dm-imu.rules)只匹配特定序列号，构建不会自动安装。若无此别名，下面终端 B 和第 3 节的实机命令都要换成同一个已核实的 IMU 路径。驱动启动时会向该串口发送配置指令。

下列终端都要先运行公共环境命令。

```bash
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
```

分别在终端 A、B 启动输入节点。把示例路径换成已经核对的实际路径。这两个节点不控制电机，IMU 驱动会访问串口。

```bash
# A
ros2 run jljwholebody_joystick joystick_node --ros-args -p device_path:=/dev/input/by-id/实际设备-event-joystick
```
```bash
# B
ros2 run dm_imu dm_imu_node --ros-args -p port:=/dev/dm_imu -p baud:=921600
```

在终端 C 执行下列检查。先回中并松开所有按键。只允许各一个可信发布者。通过后分别查看消息，确认前推时 axes[1] 为负，LT 为 axes[4]，A、X、LB、RB 分别为 buttons[0]、[2]、[4]、[5]。用 Ctrl+C 结束每次 echo。

```bash
ros2 topic info /joy
ros2 topic info /imu/data
ros2 run jljwholebody_deploy jljwholebody_deploy_node --ros-args \
  -p "config_path:=$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml" \
  -p stick_inputs_only:=true -p stick_22000_live:=false
ros2 topic echo /joy
ros2 topic echo /imu/data --qos-reliability best_effort
```

应见 `PASS neutral gamepad and upright IMU`。此检查在创建电机管理器之前退出。它不能验证手柄无线链路是否会冻结在上次输入，也不能证明 IMU 标定准确。**完成后停止 A、B，检查没有残留的同名发布者。** 现场启动器会自己启动两者。

## 3. 现场受保护试机

仅限完成第 2 节且设备负责人确认允许的现场。以下命令会使用网络和实际设备。**分段执行，每一步核实后再继续。** 示例网卡、目标 IP 和端口须与现场 LinkX 设置一致。先确认内核支持 `vcan`，路由输出的 `dev` 指向机器人专用网卡。网桥脚本会按旧 PID 文件停止进程，先检查文件和进程是否匹配。发现旧 PID 指向无关进程、其他控制器正在运行或网口不符时，先停止操作。

```bash
cd "$HOME/jlj-stick-22000"
modprobe -n vcan
ip route get 192.168.1.157
for f in /tmp/cannelloni_vcan{0..3}.pid; do
  if test -f "$f"; then echo "$f"; ps -p "$(cat "$f")" -o pid,args; fi
done
sudo ss -lunp | grep -E ':1400[0-3]([[:space:]]|$)'
```

首次启动前四个端口应空闲，最后一条无输出属正常。若内核缺少 `vcan`，请先安装与当前内核匹配的模块。使用本次构建的网桥，再逐路检查。

```bash
CANNELLONI_BIN="$PWD/third_party/cannelloni/build/cannelloni" \
  ETHERNET_INTERFACE=enp8s0 bash src/jljwholebody_bringup/scripts/start_can_bridge.sh 192.168.1.157 14000 50
for i in 0 1 2 3; do
  ip -details link show dev "vcan$i"
  ps -p "$(cat "/tmp/cannelloni_vcan$i.pid")" -o pid,args
done
sudo ss -lunp | grep -E ':1400[0-3]([[:space:]]|$)'
```

确认四路均为 `vcan`、标志含 `UP`、MTU 为 72，四个网桥进程存活，`vcan0…3` 的 PID 分别对应本机 UDP 14000…14003，远端 IP 和端口正确。**启动器只自动检查接口是否为 UP，网桥打印启动成功也不能证明电机通信正常。** 任一路不符都不要使能。按现场规程确认总线、动力、防跌支撑和急停后，使用第 2 节核对过的两个设备路径。

```bash
bash tools/stick_22000.sh --live /dev/input/by-id/实际设备-event-joystick /dev/dm_imu
```

脚本先复跑两项预检，要求在终端明确输入 `LIVE-22000`。**确认后会尝试使能电机，初始为 passive，机器人需要外部支撑。** 保持回中、静止、松开按键。CAN 预热后程序最多等待 15 秒，要求连续 0.5 秒输入有效、倾角约 5° 以内、角速度不超过 0.25 rad/s。逐轴使能时复核输入，异常中止并尝试失能。只有本次运行打开手柄策略输出，loco 仍为 shadow。

另开终端，执行第 2 节公共环境命令，持续观察完整状态。Humble 默认会截断长字符串，省略末尾的 `danc_shadow` 和 `stick_phase`。请保留 `--full-length`。

```bash
ros2 topic echo /deploy/status --full-length
```

先核对反馈新鲜度、IMU 和手柄间隔、`faults` 及模式，确认无异常再操作手柄。首次试机建议在独立终端加载同一环境，开始记录后再进 fixed。

```bash
ros2 bag record /joy /imu/data /deploy/joint_states /deploy/mode /deploy/status /deploy/errors
```

## 4. 从 fixed 切到 SuperMimic，用手柄走、停、再走

先看 `/deploy/status`。本版 SuperMimic 的模式名是 **`danc`**。实机接管看 `mode=danc` 和 `danc_shadow=false`，同一行的 `shadow=true` 属于旧 loco。**不要用 A + RB 切换**，那会进入旧 loco，在本配置下支撑会减弱。每次只按一组组合键，用完全部松开。

| 操作 | 预期状态和继续条件 |
|---|---|
| 1. 左杆回中，按 **A + LT**，随后全部松开 | LT 读数至少 0.5。看到 `mode=fixed` 后等满 **5 秒**，确认双脚着地、身体静止、反馈正常。 |
| 2. 保持回中，按 **RB + X** 并松开 | 确认 `mode=danc` 和 `danc_shadow=false`。前 1 秒平滑接管，前 2 秒重点观察腰踝和俯仰。首次只做接管，不推杆。 |
| 3. 继续回中，等 `stick_phase=ready` | 从接管开始另等约 **5 秒**，还需连续 25 帧回中并稳定。以状态为准，勿提前顶住摇杆。 |
| 4. 确认有足够空间后，**左杆前推并保持** | 有效前进量达到 0.35 后进入 `walk`。看 `joy_cmd` 的第一项，向前为正。 |
| 5. **松杆回中并保持** | 前进量低于 0.15 请求收步，可能先等 `stop_queued`，再到 `braking`、`stopped`。等到 `ready_stopped` 才能再次推杆。 |
| 6. 再次前推并保持 | `restart_transfer` 过渡约 2 秒，再进入 `walk`。无需再次按 RB + X。 |

### 按了没反应，先看当前状态

- 仍为 `fixed` 时，确认过渡已结束、左杆已回中、手柄数据在更新。松开所有按键再按一次 RB + X。一直按住不会在等待结束后自动切换。
- 停在 `standing` 或 `stopped` 时，保持回中并检查 IMU 和关节速度。就绪要求倾角约 5° 以内、机身角速度不超过 0.25 rad/s、各关节速度绝对值不超过 0.20 rad/s。
- 起步准备的前约 0.8 秒就松杆会取消起步，回到 `standing` 后等 `ready`。在 `restart_transfer` 中松杆并保持回中，过渡结束也会回到 `standing`。状态每秒发布一次，短暂阶段可能看不到。
- 在 `stop_queued` 阶段重新前推会取消排队收步。要停就保持回中。出现故障并转入 `passive` 时仍可能有电机输出，按现场规程中止并检查，勿反复切换。

**松杆会继续走一段，不能当急停。** 18 个指定松杆场景首次确认停稳用时 2.40–2.94 秒，最远净移约 28 cm。其他起步相位单等制动入口就可能达 3.74 秒，28 cm 不能作为安全距离。出现后仰、蹬地、异常振荡、反馈中断或失控时，按现场急停与防跌规程中止。A + LB 进入 passive 会降低支撑，不能代替硬件急停。正常退出前先由支撑机构承重，再切 passive、结束程序并确认所有电机失能。

## 5. 配置和故障定位

专用入口为 [stick_22000.sh](tools/stick_22000.sh)，无参数默认只做检查。它使用[独立 YAML](src/jljwholebody_deploy/config/deploy.stick_22000.yaml)、[策略目录](src/jljwholebody_deploy/config/policies/supermimic/stick_22000)及原 loco 站姿坐标。不要手改 shadow、力矩范围或禁用补偿。模型与反馈控制互相配套。配置或代码有改动须重建、重跑验收。

- `Wrong overlay` 时换新终端，退出 Conda 并重建本仓库。不能复用旧的 build/install。
- `motor startup blocked` 时核对重复发布者、手柄回中、时间戳、IMU 方向及输入频率。运行期间注意 `/deploy/errors` 和 `~/.jljwholebody/deploy_errors.log`。
- `Stick feedback older than 10 ms` 表示反馈已超过补偿验证范围。检查总线、线程调度、控制机负载和丢帧。不要放宽阈值继续试走。
- 回退时先确认断电和控制进程退出。保留故障日志、版本号和现场数据，再换回已验证的整套工作区。不要混用两版模型、配置和驱动。

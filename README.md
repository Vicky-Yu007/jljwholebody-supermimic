# JLJ 全身机器人 · SuperMimic 手柄版 22000 步

**当前交接分支为 `feature/stick-22000-handoff`。只验证过离线软件和 MuJoCo，尚未通过实机验收。** 支持左杆前推直走、松杆收步、停稳后再起步。没有转向、后退或连续调速。

第一次拿到仓库先做第 1 节。只看仿真请读[离线回放和 Viser](offline/stick22000_fixed/README.md)。现场由熟悉该机的操作员核对第 2 节，满足条件后才进入第 3 节。**不要直接调用默认 launch、旧版 20000 步脚本或改 YAML 解除保护。** [原项目说明](README.legacy.md)保留了旧策略和调试方法，使用的配置不同。

## 1. 从空目录构建和预检

验证环境为 Ubuntu 22.04 x86-64、ROS 2 Humble、系统 Python 3 与 ONNX Runtime CPU 1.22.0。以下命令用 Bash，在未加载其他机器人工作区的终端执行。无需训练服务器、GPU、实体手柄或机器人。使用本分支自带的 ONNX、目标帧和控制配置，无需另找 .pt。

```bash
git clone --single-branch --branch feature/stick-22000-handoff \
  https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000"
cd "$HOME/jlj-stick-22000"
git rev-parse HEAD
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake curl iproute2 iputils-ping \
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
3. 确认两脚着地时的机身水平、IMU 安装方向、角速度单位和轴符号。用 `ls -l /dev/input/by-id/*event-joystick /dev/dm_imu` 找到本机实际设备，检查读写权限。下列终端都要先运行公共环境命令。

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

仅限完成第 2 节且设备负责人确认允许的现场。以下命令会使用网络和实际设备。先确认网卡、目标 IP、四路端口及路由。示例沿用原项目参数，网桥脚本会重启其管理的旧桥。按现场规程确认电源、悬挂和急停后执行。

```bash
cd "$HOME/jlj-stick-22000"
ip route get 192.168.1.157
ETHERNET_INTERFACE=enp8s0 bash src/jljwholebody_bringup/scripts/start_can_bridge.sh 192.168.1.157 14000 50
bash tools/stick_22000.sh --live /dev/input/by-id/实际设备-event-joystick /dev/dm_imu
```

脚本先复跑两项预检，要求在终端明确输入 `LIVE-22000`。**确认后会尝试使能电机，初始为 passive，机器人需要外部支撑。** 保持回中、静止、松开按键。CAN 预热后程序最多等待 15 秒，要求连续 0.5 秒输入有效、倾角约 5° 以内、角速度不超过 0.25 rad/s。逐轴使能时复核输入，异常中止并尝试失能。只有本次运行打开手柄策略输出，loco 仍为 shadow。

另开终端，执行第 2 节公共环境命令，再运行 `ros2 topic echo /deploy/status`。观察状态、反馈新鲜度、IMU 和手柄间隔、faults 及 danc_shadow。首次试机建议同时记录以下数据。

```bash
ros2 bag record /joy /imu/data /deploy/joint_states /deploy/mode /deploy/status /deploy/errors
```

## 4. 正式策略部署

| 操作 | 预期状态和继续条件 |
|---|---|
| 按 A + LT，随后全部松开 | 进入 fixed，过渡 5 秒。确认脚底接触、身体静止、反馈正常。 |
| 左杆回中，按 RB + X 并松开 | 进入 danc，确认 `danc_shadow=false`。前 1 秒平滑接管，前 2 秒重点观察腰踝和俯仰。首次只做接管，不推杆。 |
| 等待 `stick_phase=ready` | 策略接管至少 5 秒且连续 25 帧回中并稳定。如果一直不就绪，检查 IMU、关节速度和手柄，勿提前顶住摇杆。 |
| 确认有足够空间后左杆前推并保持 | 有效前进量达到 0.35 后进入 walk。A + RB 是旧 loco，勿用来启动本策略。 |
| 左杆松回中位 | 低于 0.15 请求收步，按步态依次进入 stop_queued 或 braking，再到 stopped。保持回中直到 ready_stopped。 |
| 再次前推并保持 | restart_transfer 过渡约 2 秒，再进入 walk。先做短距离、停稳，再测试二次起步。 |

**松杆会继续走一段，不能当急停。** 18 个指定松杆场景首次确认停稳用时 2.40–2.94 秒，最远净移约 28 cm。其他起步相位单等制动入口就可能达 3.74 秒，28 cm 不能作为安全距离。出现后仰、蹬地、异常振荡、反馈中断或失控时，按现场急停与防跌规程中止。A + LB 进入 passive 会降低支撑，不能代替硬件急停。正常退出前先由支撑机构承重，再切 passive、结束程序并确认所有电机失能。

## 5. 配置和故障定位

专用入口为 [stick_22000.sh](tools/stick_22000.sh)，无参数默认只做检查。它使用[独立 YAML](src/jljwholebody_deploy/config/deploy.stick_22000.yaml)、[策略目录](src/jljwholebody_deploy/config/policies/supermimic/stick_22000)及原 loco 站姿坐标。不要手改 shadow、力矩范围或禁用补偿。模型与反馈控制互相配套。配置或代码有改动须重建、重跑验收。

- `Wrong overlay` 时换新终端，退出 Conda 并重建本仓库。不能复用旧的 build/install。
- `motor startup blocked` 时核对重复发布者、手柄回中、时间戳、IMU 方向及输入频率。运行期间注意 `/deploy/errors` 和 `~/.jljwholebody/deploy_errors.log`。
- `Stick feedback older than 10 ms` 表示反馈已超过补偿验证范围。检查总线、线程调度、控制机负载和丢帧。不要放宽阈值继续试走。
- 回退时先确认断电和控制进程退出。保留故障日志、版本号和现场数据，再换回已验证的整套工作区。不要混用两版模型、配置和驱动。

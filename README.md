# JLJ 全身机器人 · SuperMimic 手柄版 22000 步

**直接克隆[本仓库](https://github.com/Vicky-Yu007/jljwholebody-supermimic)即可获得 22000 步手柄版。** 无需切换分支，也无需另找训练仓库、权重或参考动作。部署用的 ONNX、六份权重分卷、2300 帧参考和控制配置都在仓库里。构建时自动合并权重并校验。

左杆前推直走，松杆收步，停稳后可再次前推。当前不支持转向、后退或连续调速。**本版通过了离线软件检查和指定的 MuJoCo 测试，尚未通过实机验收。** 首次接管只观察站立，不推杆。**旧版用户应在新目录重新构建并完成预检。** 本次修正在 C++ 控制和反馈补偿中，单独复制同一份 22000 步 ONNX 不会更新控制。

| 现在要做什么 | 从哪里开始 |
|---|---|
| 第一次拿到仓库 | [1. 克隆、构建与离线预检](#install)，全程不接电机 |
| 到实验室核对手柄、IMU 和电机 | [2. 不使能电机的现场检查](#inputs) |
| 核对网桥、准备受保护试机 | [3. 现场启动](#live)，确认后会尝试使能电机 |
| 查看模式、按键和起停顺序 | [4. 从 fixed 切到 SuperMimic](#gamepad)，先完成前面各项检查 |
| 看历史测试或复现 MuJoCo / Viser | [离线仿真说明](offline/stick22000_fixed/README.md)，另行复现仿真需要实验室资产 |

现场只用 [`tools/stick_22000.sh`](tools/stick_22000.sh)。不要直接运行默认 launch、旧版脚本或手改 YAML 解除保护。真实硬件 bringup 和部署节点不能同时控制电机。

<a name="install"></a>

## 1. 从空目录构建和预检

使用已配置 ROS 2 Humble 软件源并安装 Humble 的 Ubuntu 22.04 x86-64 主机。打开未加载其他机器人工作区的 Bash 终端，退出 Conda，使用系统 Python 3。推理用 ONNX Runtime CPU 1.22.0，不需要 GPU 或训练服务器。以下命令分段执行，任何一步失败都先停下排查。

### 1.1 首次克隆

已有 Git 可跳过安装。下文统一使用 `$HOME/jlj-stick-22000`。若已克隆到别处，后面所有终端都进入你的实际仓库目录。若目标目录是旧版，请另选空目录，保留旧文件。

```bash
sudo apt-get update
sudo apt-get install -y git
```

在同一个终端执行下列命令。若克隆中断，检查网络后用空目录重试。

```bash
git clone https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000"
cd "$HOME/jlj-stick-22000"
git log -1 --oneline
head -n 1 README.md
ls tools/stick_22000.sh src/jljwholebody_deploy/config/deploy.stick_22000.yaml
```

确认标题含「SuperMimic 手柄版 22000 步」，且两个文件都存在。记录上面的提交号，便于复现实验。以前克隆的目录不会随 GitHub 默认分支变化而自动更新。

### 1.2 安装依赖

```bash
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake curl iproute2 iputils-ping kmod procps \
  python3-colcon-common-extensions python3-evdev python3-yaml python3-rosdep \
  libboost-dev libeigen3-dev libyaml-cpp-dev ros-humble-hardware-interface
```

首次使用 rosdep 且系统还未初始化时，先运行一次 `sudo rosdep init`。已初始化的机器直接继续。

```bash
rosdep update
rosdep install --from-paths src/serial src/dm_imu src/jljwholebody_hardware \
  src/jljwholebody_joystick src/jljwholebody_deploy --ignore-src -y --skip-keys=ament_python --rosdistro humble
```

首次安装 ONNX Runtime 时运行下面一条。安装成功后重复构建可跳过，脚本会拒绝覆盖已有目录。

```bash
bash tools/setup_ort.sh
```

不能联网下载时，改用 `bash tools/setup_ort.sh /绝对路径/onnxruntime-linux-x64-1.22.0.tgz`，同样会检查 SHA-256。已有相同版本的 C++ 发行包可改用 `export ONNXRUNTIME_ROOT=/绝对路径/onnxruntime-linux-x64-1.22.0`。ARM64 尚未验证，不能安装 x64 包。

### 1.3 构建并验收软件

以下命令不打开硬件。回到已构建的同一版本时，可以直接从 `--check` 开始。更新代码或配置后，重新构建再验收。

```bash
cd "$HOME/jlj-stick-22000"
bash tools/build_stick.sh
bash src/jljwholebody_bringup/scripts/build_cannelloni.sh
bash tools/stick_22000.sh --check
bash tools/stick_22000.sh --launch-check
(cd offline/stick22000_fixed && python3 report_handoff.py && python3 report_stand30.py && python3 report_stand30.py --long-pause && python3 report_extra.py)
```

- 构建应完成 5 个 ROS 包和 Cannelloni 网桥。若权重合并或校验失败，请重新用空目录克隆，勿混用旧文件。
- `--check` 核对配置、29 轴映射、并联反馈、手柄输入、接管补偿、再次起停和异常处理。末尾应见 `PASS stick 22000 offline preflight`。合成输入有一项故意等待 15 秒以测试拒绝使能。
- `--launch-check` 通过实际 ROS launch 加载节点。核对 `stick_22000`、`2300 frames at 50 Hz`、`shadow=true`、`hardware was not opened` 和进程正常退出。另一个 490 维 ONNX 属于保留的 loco。手柄策略为 930 维历史、680 维参考、29 维输出。
- 最后一行只复核仓库内的七份结果表，应为 44/44、44/44、18/18、33/33、3/3、15/15、1/1。[重新计算闭环仿真](offline/stick22000_fixed/README.md)另需实验室的模型和初态。任何失败都先保留 `log/preflight.*`、`log/stick-launch.*` 和提交号，不要带故障试机。

<a name="inputs"></a>

## 2. 到实验室后先核对，不使能电机

1. 确保机器人有独立防跌支撑、硬件急停和现场监护。先断开电机动力，按实验室流程验证急停。确认没有旧 deploy、真实 bringup、ros2_control 或其他进程占用总线、手柄和 IMU。
2. 按[电机配置](src/jljwholebody_deploy/config/motors_22000.yaml)逐轴核对型号、CAN 通道、ID、方向、零位和固件 MIT 编码范围。尤其确认四个 4340 踝电机的配置为速度 ±10 rad/s、力矩 ±40 N·m，腰部并联电机 MIT 力矩为 ±30 N·m。**额定或峰值力矩不能证明固件编码量程相同。** 量程不符会改变指令和反馈，未核实时不要使能。
3. 在水平地面确认两脚贴地、机身水平、IMU 安装方向、角速度单位和轴符号。用 `ls -l /dev/input/by-id/*event-joystick` 和 `ls -l /dev/serial/by-id/` 核对设备身份和权限。`/dev/dm_imu` 是实验室别名，[示例 udev 规则](src/dm_imu/config/99-dm-imu.rules)只匹配特定序列号，构建不会自动安装。若无此别名，下面终端 B 和第 3 节的实机命令都要换成同一个已核实的 IMU 路径。驱动启动时会向该串口发送配置指令。

下列终端都要先运行公共环境命令。核对手柄和 IMU 时使用 A、B、C 三个终端。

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

在终端 C 先确认每个话题都只有一个可信发布者（`Publisher count: 1`）。如果是 0 或大于 1，先排查设备和重复节点。

```bash
ros2 topic info /joy
ros2 topic info /imu/data
```

左杆回中、松开所有按键，保持机身静止，在 C 中运行输入检查。

```bash
ros2 run jljwholebody_deploy jljwholebody_deploy_node --ros-args \
  -p "config_path:=$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml" \
  -p stick_inputs_only:=true -p stick_22000_live:=false
```

看到 `PASS neutral gamepad and upright IMU` 且程序正常退出后，在 C 中逐条检查。核对前推时 `axes[1]` 为负、LT 对应 `axes[4]`、A / X / LB / RB 对应 `buttons[0] / [2] / [4] / [5]`。每条命令用 Ctrl+C 结束。

```bash
ros2 topic echo /joy --full-length
```

```bash
ros2 topic echo /imu/data --qos-reliability best_effort
```

上述输入检查在创建电机管理器之前退出。它不能验证手柄无线链路是否会冻结在上次输入，也不能证明 IMU 标定准确。**完成后停止 A、B，检查没有残留的同名发布者。** 现场启动器会自己启动两者。

<a name="live"></a>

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

确认四路均为 `vcan`、标志含 `UP`、MTU 为 72，四个网桥进程存活，`vcan0` 到 `vcan3` 的 PID 依次对应本机 UDP 14000 到 14003，远端 IP 和端口正确。**启动器只自动检查接口是否为 UP，网桥打印启动成功也不能证明电机通信正常。** 任一路不符都不要使能。按现场规程确认总线、动力、防跌支撑和急停后，使用第 2 节核对过的两个设备路径。

```bash
bash tools/stick_22000.sh --live /dev/input/by-id/实际设备-event-joystick /dev/dm_imu
```

在实机终端保留启动器运行。脚本先复跑两项预检，要求在终端明确输入 `LIVE-22000`。**确认后会尝试使能电机，初始为 passive，机器人需要外部支撑。** 保持回中、静止、松开按键。CAN 预热后程序最多等待 15 秒，要求连续 0.5 秒输入有效、倾角约 5° 以内、角速度不超过 0.25 rad/s。逐轴使能时复核输入，异常中止并尝试失能。只有本次运行打开手柄策略输出，loco 仍为 shadow。

另开终端，执行第 2 节公共环境命令，持续观察完整状态。Humble 默认会截断长字符串，省略末尾的 `danc_shadow` 和 `stick_phase`。请保留 `--full-length`。

```bash
ros2 topic echo /deploy/status --full-length
```

先核对反馈新鲜度、IMU 和手柄间隔、`faults` 及模式，确认无异常再操作手柄。首次试机建议在独立终端加载同一环境，开始记录后再进 fixed。

```bash
ros2 bag record /joy /imu/data /deploy/joint_states /deploy/mode /deploy/status /deploy/errors
```

<a name="gamepad"></a>

## 4. 从 fixed 切到 SuperMimic，用手柄走、停、再走

**保留 22000 步原权重和按键。** 这版在固定站姿过渡时用俯仰角速度减晃，接管时让策略更早参与平衡。行走中用接管时的朝向做小幅航向修正。它不测量实机的平面位置，仍可能向一侧走偏。

**两段等待分别计时。** 进入 `fixed` 后先等站姿过渡结束，按 RB + X 成功切换后还要等策略就绪。

本版 SuperMimic 的模式名是 **`danc`**。在 `/deploy/status` 里确认 `mode=danc` 和 `danc_shadow=false`，同一行的 `shadow=true` 属于旧 loco。**不要用 A + RB 切换**，那会进入旧 loco，在本配置下支撑会减弱。每次只按一组组合键，用完全部松开。

| 操作 | 预期状态和继续条件 |
|---|---|
| 1. 左杆回中，按 **A + LT**，随后全部松开 | LT 读数至少 0.5。看到 `mode=fixed` 后等满 **5 秒**，确认双脚着地、身体静止、反馈正常。 |
| 2. 保持回中，按 **RB + X** 并松开 | 确认 `mode=danc` 和 `danc_shadow=false`。前 1 秒平滑接管，前 2 秒重点观察腰踝和俯仰。首次只做接管，不推杆。 |
| 3. 继续回中，等 `stick_phase=ready` | 从接管开始另等约 **5 秒**，还需连续 25 帧回中并稳定。以状态为准，勿提前顶住摇杆。 |
| 4. 确认有足够空间后，**左杆前推并保持** | 有效前进量达到 0.35 后进入 `walk`。看 `joy_cmd` 的第一项，向前为正。 |
| 5. **松杆回中并保持** | 前进量低于 0.15 请求收步，可能先等 `stop_queued`，再到 `braking`、`stopped`。等到 `ready_stopped` 才能再次推杆。 |
| 6. 再次前推并保持 | `restart_transfer` 过渡约 2 秒，再进入 `walk`。无需再次按 RB + X。 |

按 RB + X 时会重新检查 IMU。消息接收后已超过 40 ms、倾角大于约 5° 或角速度大于 0.25 rad/s 时保留 fixed，拒绝切换。先确认机身稳定和传感器正常，再松开组合键重新按。若仍在摆动，按现场规程中止，不要靠反复按键尝试接管。

### 先确认接管与长站

在防跌保护下，切入后先回中观察 30 秒。

[33 组长站测试](offline/stick22000_fixed/README.md)均完成两次起停。这组测试的前两秒最大平面位移为 6.25 cm，另一组 44 项接管时扰动测试的最大值为 9.68 cm。标准姿态连续前推 30 秒至收步后的最大横偏为 32.4 cm。这 33 组中，首次松杆后最长用了 5.16 秒才重新就绪。实机可能需要更多时间和空间。松杆后等到 `ready_stopped` 再推，紧急情况按现场急停规程处理。

30 秒是现场测试的观察时长，正常起步由就绪状态决定。首次站立补偿会在就绪后逐渐稳定髋膝，推杆后用 0.6 秒退出。再次停稳后沿用收步姿态。俯仰修正以平地双脚贴地为前提。左右腿推算结果一致也不能证明两脚都受力，坡面、单脚悬空或防跌装置提起机身时不要推杆。

观察 `/deploy/status` 的 `stick_pitch_bias_deg` 和 `stick_feedback_ms`。前者是加在策略观测上的俯仰补偿量，最大绝对值为 2°，收步时逐渐退出。后者是两腿 12 个电机反馈中最短的接收后等待时间，用于判断是否整组腿部反馈都晚到。它不包含接收前的链路延迟。任一电机反馈超出 10 ms 的保护仍独立生效。接管期间发现持续摆动、脚底滑动或姿态异常，按现场规程中止。

### 按了没反应，先看当前状态

- 仍为 `fixed` 时，确认过渡已结束、左杆已回中、手柄数据在更新。松开所有按键再按一次 RB + X。一直按住不会在等待结束后自动切换。
- 停在 `standing` 或 `stopped` 时，保持回中并检查 IMU 和关节速度。就绪要求倾角约 5° 以内、机身角速度不超过 0.25 rad/s、各关节速度绝对值不超过 0.20 rad/s。
- 检查 `stick_gate`。`settling` 表示等待稳定，`neutral_required` 表示需要回中，`tilt`、`gyro`、`joint_speed` 分别表示原始倾角、机身角速度或关节速度超出起步条件。保持回中，检查支撑、传感器和姿态，勿用偏置或改限值强行起步。
- 起步准备的前约 0.8 秒就松杆会取消起步，回到 `standing` 后等 `ready`。在 `restart_transfer` 中松杆并保持回中，过渡结束也会回到 `standing`。状态每秒发布一次，短暂阶段可能看不到。
- 在 `stop_queued` 阶段重新前推会取消排队收步。要停就保持回中。出现故障并转入 `passive` 时仍可能有电机输出，按现场规程中止并检查，勿反复切换。

**松杆会继续走一段，不能当急停。** 18 个指定松杆场景首次确认停稳用时 2.40–2.94 秒，最远净移约 28 cm。33 组长站压力测试中，首次松杆到重新就绪最长 4.54 秒。其他起步相位单等制动入口就可能达 3.74 秒。上述数据不能作为安全距离。出现后仰、蹬地、异常振荡、反馈中断或失控时，按现场急停与防跌规程中止。A + LB 进入 passive 会降低支撑，不能代替硬件急停。

## 5. 退出和故障定位

正常结束时先松杆并确认站稳。让支撑机构承重后，按 **A + LB** 进入 `passive`。在启动器终端按 Ctrl+C，检查退出日志并按实验室流程逐轴确认失能。`passive` 本身不代表电机已失能。若未收到失能确认，请按现场安全规程处理，勿移除支撑。

专用入口为 [stick_22000.sh](tools/stick_22000.sh)，无参数默认只做检查。它使用[独立 YAML](src/jljwholebody_deploy/config/deploy.stick_22000.yaml)、[策略目录](src/jljwholebody_deploy/config/policies/supermimic/stick_22000)及原 loco 站姿坐标。不要手改 shadow、力矩范围或禁用补偿。模型与反馈控制互相配套。配置或代码有改动须重建、重跑验收。

- `Wrong overlay` 时换新终端，退出 Conda 并重建本仓库。不能复用旧的 build/install。
- `motor startup blocked` 时核对重复发布者、手柄回中、时间戳、IMU 方向及输入频率。运行期间注意 `/deploy/errors` 和 `~/.jljwholebody/deploy_errors.log`。
- `Stick feedback older than 10 ms` 表示反馈已超过补偿验证范围。检查总线、线程调度、控制机负载和丢帧。不要放宽阈值继续试走。
- 回退时先确认断电和控制进程退出。保留故障日志、版本号和现场数据，再换回已验证的整套工作区。不要混用两版模型、配置和驱动。

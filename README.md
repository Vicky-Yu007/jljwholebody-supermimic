# JLJ 全身机器人 · 原行走策略与 SuperMimic 手柄版 22000 步

**默认分支已包含 22000 步手柄版和 IMU 修正，直接克隆即可。** 下次去实验室只排查 IMU 和电机时，先看 [1.1 克隆](#install)，再做 [不使能电机的一键检测](#bench22000)。在已准备好的仓库根目录运行 `bash tools/check22000.sh`，先看左肩 yaw 的结果。

> **暂缓上机。** 请先读[三次现场切换复盘、仿真结果与复现步骤](offline/stick22000_fixed/README.incident.md)。此分支尚未验证实物 IMU 安装方向和电机反馈时序。下方历史数据与现场操作流程不能作为本次上机许可。

本分支保留两套独立策略。每轮在终端 A 选一套，进入 `fixed` 后只接受该套的行走组合键。本次仅调整 `stick22000` 的姿态解读和接管控制，`loco` 仅用于对照。

| 本轮选择 | 进入固定站姿 | 选择行走策略 | 终端 C 应看到 | 摇杆功能 |
|---|---|---|---|---|
| `loco` 原行走 | A + LT | **A + RB** | `mode=loco`、`shadow=false` | 左杆前后及横移，右杆水平转向 |
| `stick22000` SuperMimic | A + LT | **RB + X** | `mode=danc`、`danc_shadow=false` | 左杆前推直走，回中收步，停稳后可再推 |

**换策略需结束本轮、确认失能、重新建目录，再选另一套。** [单策略启动器](tools/one_policy.sh)给本轮分配独立手柄话题，在原手柄消息发布前过滤组合键。按另一套行走键不会换策略，也不会让机器人停步。两套策略都保留 A + LB 进入弱支撑 `passive`。它不能代替硬件急停。

> **两套入口均只做了离线配置检查，手柄与真机联动仍未验收。** 原版结果保留作历史对照。先断开电机动力完成离线检查和按键验证。肩关节锁住、反馈丢失或 MIT 量程不一致时，两套策略都不要使能。第 3、4 节仅供排除问题并完成验证后现场使用。

两套策略沿用各自的 C++ 配置和模型。部署用的 ONNX、22000 权重分卷、2300 帧参考和配套控制配置均在仓库内。首次使用或更新版本时，用新目录构建并检查。单独复制 ONNX 不会更新控制与反馈补偿。

## 后续部署顺序速查

只做[无使能检测](#bench22000)时，不执行此表中的部署流程。

在**同一台控制电脑、同一用户**下开三个本地 Bash 终端。先退出 Conda，不加载其他机器人工作区。以下按时间顺序分段执行，**不要把整页一起粘贴**。任何一步失败都先停下排查。

| 顺序 | 终端 A · 部署 | 终端 B · 录包 | 终端 C · 监视 |
|---|---|---|---|
| [1 初次安装](#install) | 克隆、编译、离线自测 | — | — |
| [2 每轮准备](#inputs) | 建本轮目录，单独开手柄 | 单独开 IMU | 检查输入。通过后 A、B 停掉单独节点 |
| [3 启动前](#live) | 核对网桥，**选定一套，停在对应确认提示** | 开始录制，等 `Recording...` | 开始监视，等待状态 |
| [4 现场接管](#gamepad) | 经现场确认后才使能，按手柄操作 | 确认 8 个订阅，保持录制 | 核对 `passive → fixed → loco` 或 `danc`，监视故障 |
| [5 正常收尾](#finish) | 先支撑、退出控制、核实失能 | **最后**按一次 Ctrl+C，自动提取 | 在 A 安全退出后停止监视 |
| [6 查数据](#data) | — | 查看切换前后各 2 秒，保存原包 | — |

**以下流程只用单策略入口。** 原启动器和直接 ROS launch 没有这里的按键隔离。不要并行运行其他控制器、手柄节点或录包回放。出现倾倒、持续振荡或反馈异常，立即按现场急停和防跌规程中止。不要徒手接机器人，也不要为了录满两秒推迟急停。

<a name="install"></a>

## 1. 终端 A · 首次克隆、构建与离线自测（断开电机动力）

使用已配置 ROS 2 Humble 软件源并安装 Humble 的 Ubuntu 22.04 x86-64 主机。使用系统 Python 3。推理用 ONNX Runtime CPU 1.22.0，不需要 GPU 或训练服务器。以下命令分段执行，任何一步失败都先停下排查。

### 1.1 首次克隆

已有 Git 可跳过安装。下文统一使用 `$HOME/jlj-stick-22000`。若已克隆到别处，后面所有终端都进入你的实际仓库目录。若目标目录是旧版，请另选空目录，保留旧文件。

```bash
sudo apt-get update
sudo apt-get install -y git
```

在同一个终端执行下列命令。若克隆中断，检查网络后用空目录重试。

```bash
test ! -e "$HOME/jlj-stick-22000" || { echo "请换新目录"; exit 1; }
git clone https://github.com/Vicky-Yu007/jljwholebody-supermimic.git "$HOME/jlj-stick-22000" || exit
cd "$HOME/jlj-stick-22000" || exit
git log -1 --oneline
head -n 1 README.md
ls tools/{check22000.sh,one_policy.sh,one_policy.py,one_policy_pad.py,stick_22000.sh,new_trial.sh,record_handoff.sh,handoff_qos.yaml,extract_handoff.py,test_extract_handoff.py} src/jljwholebody_deploy/config/deploy.stick_22000.yaml
```

确认标题含「SuperMimic 手柄版 22000 步」，且列出的工具和配置都存在。记录上面的提交号，便于复现实验。以前克隆的目录不会随 GitHub 默认分支变化而自动更新。

<a name="bench22000"></a>

### 1.1a 只检查 IMU 和 29 轴通信，不使能电机

**下次到实验室，做完这一节就停止。** 只用一个普通用户终端，无需手柄、ONNX、训练文件或部署节点。不要启动 `--live`，不要按策略切换键。下方的三个部署终端属于后续独立流程。

#### 新克隆后准备一次

完成 [1.1 克隆](#install) 后，在仓库根目录运行。已有相同版本构建的工作区可以先运行最后两条命令。两条都通过就不用重新编译。这里用 Ubuntu 22.04 和 ROS 2 Humble，先退出 Conda。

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

`--self-test` 用模拟数据检查判定逻辑，末尾应显示 `OK`。`--check-build` 检查当前目录的驱动、网桥、配置和工具，末尾应显示 `PASS`。这两条命令都不会打开硬件。如果换了克隆目录，请在新目录构建，勿从其他工作区复制二进制文件。

#### 每次到现场

1. 先让独立工装承重，确认急停可用、现场有人监护。按实验室规程隔离电机动力。断电接好 IMU 和网线，禁止带电插拔。关闭部署、其他控制程序、手柄节点、IMU 节点、录包回放和其他 CAN 读写工具。检查其他控制机也已退出。
2. 只接一台 DM-IMU-L1，确认普通用户有串口读写权限。驱动使用 921600 波特率，关闭配置与保存，要求设备已连续输出约 1000 Hz 的加速度、角速度和欧拉角。识别不到或有多个匹配设备时，核对 `ls -l /dev/serial/by-id/`，不要猜串口。
3. 现场使用独立有线网卡，本机 `192.168.1.158` 直连 LinkX `192.168.1.157`，UDP 14000–14003。用 `ip route get 192.168.1.157` 核对。脚本按路由识别网卡，不更改网卡地址或路由。无需预先开网桥。

在仓库根目录运行下面这一条，保持终端交互。不要给整条命令加 `sudo`，不要用管道自动回答提示。

```bash
bash tools/check22000.sh
```

- **IMU 两轮**。每轮中立时按回车，等屏幕提示。先前倾，再单独向机器人自身右侧倾。每轮约 10 秒，依次保持中立、缓慢倾斜约 3°、保持、缓慢回中、保持中立。仅用可控工装调整，禁止徒手推晃或扶住机器人。不能安全调整就输入 `s` 跳过该轮，两轮都跳过仍可单查 CAN，整体验收会记作未完成。输入 `q` 可退出。
- **CAN 状态读取**。回到中立、锁定支撑。按现场规程确认通信电源可用、驱动已失能且不会产生驱动力。无法做到时退出，勿为获得回复解除安全隔离。回车核对网卡和地址。确认无其他控制器、急停可用后才手动输入大写 `CAN`。其他输入结束，不发查询。按提示输入本机 sudo 密码，仅用于限时抓包和必要的临时虚拟接口管理。
- **等到打印结果文件**。脚本复用通过核对的四路网桥，或临时建立四路隧道，结束时只清理本次创建的资源。CAN 抓包约 26 秒。按 Ctrl+C 可中止。若显示已使能、故障或未知状态，按现场规程立即处理，脚本不会代替急停或发送失能指令。

[检测脚本](tools/bench22000/bench.py)按[本版电机表](src/jljwholebody_deploy/config/motors_22000.yaml)逐轴主动查询状态。只允许固定的 CAN FD 状态请求（仲裁 ID `0x7FF`，数据含目标 ID 和 `0xCC`），接收普通 CAN 或 CAN FD 回复。不发运动、使能、失能、清错、校零或写参数命令。发现其他流量、已使能、故障、错误帧或抓包中断会停止查询。某轴超时会记录未回，若当前轮能完成则不再开始下一轮。

#### 先看左肩 yaw 和结论

终端会打印本次独立目录 `~/jlj-tests/no_enable_日期_时间_随机串/`。以实际输出为准，勿用上一轮结果。先看 `summary.txt` 中的「左肩 yaw 对照」和最终结论。数据留在本机，勿把抓包和现场日志提交到公开仓库。

| 查看内容 | 怎样判断 |
|---|---|
| `imu_result.csv` | 前倾和右倾都应显示「方向一致」。脚本按 22000 手柄版的约定修正姿态 XY，保留陀螺仪原值。指定动作下，修正后角度、去程积分和比力估角应为正，回程积分应为负。静止、采样间断或动作串轴时不能确认。此检查不验证偏航和安装部位。 |
| `motors.csv` | 每轴应有 10 次请求和 10 个失能回复，`no_reply`、`unexpected`、`ge10` 都为 0，逐帧匹配后显示 29/29。收到状态用应用往返计时，达到 10 ms 标记慢回，等满 250 ms 未收到单独记未回。 |
| `left_shoulder_yaw.csv` | 左肩在 `vcan0`，电机 ID `0x03`，反馈 ID `0x13`（CSV 中是十进制 3 和 19）。逐轮看 `response_ms`、`wire_ms` 和 `link`。未发到该轴就没有这一文件。右肩同 ID 在 `vcan1`，不能替代左肩。 |
| `matched.csv`、`linkx.pcap` | 应用慢而网卡往返快，先查主机调度和隧道。网卡有请求但没有对应回复，先查 LinkX 对应通道、过滤规则、总线与电机配置。网卡收到而应用没收到，先查主机接收路径。抓包不完整时不下结论。 |

**左肩判断顺序**。先对比同路的左肩 pitch、roll 和左肘，再看右肩 yaw。只有左肩 yaw 异常时优先核对该轴 ID、反馈 ID 和局部接线。同路多轴异常时优先查共用通道。两侧 yaw 都异常时核对两路 `0x03/0x13` 映射和过滤。断电后再检查接线。仅凭无回复无法认定哪台电机损坏。

**本节到此结束。** 只有两轴方向一致、29 轴十轮完整、抓包无异常时脚本才返回 0。任何跳过、异常、中断都不能当作通过。静态查询往返时间和 500 Hz 控制中反馈距离上次更新的时间含义不同。即使本次通过，也不能排除带载时的 10 ms 超时，不能据此直接使能或切换策略。

### 1.2 完整部署环境依赖（仅做无使能检测可跳过）

```bash
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake curl iproute2 iputils-ping kmod procps psmisc tcpdump \
  python3-colcon-common-extensions python3-evdev python3-yaml python3-rosdep \
  libboost-dev libeigen3-dev libyaml-cpp-dev ros-humble-hardware-interface \
  ros-humble-ros2bag ros-humble-rosbag2-transport ros-humble-rosbag2-storage-default-plugins \
  ros-humble-rclpy ros-humble-ros2topic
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
(cd offline/stick22000_fixed && python3 report_handoff.py && python3 report_stand30.py && python3 report_stand30.py --long-pause && python3 report_extra.py)
)
```

- 提取自测应显示 `Ran 4 tests` 和 `OK`，覆盖多次切换、无有效切换、窗口不完整和异常数据库。只使用临时模拟数据。
- 构建应完成 5 个 ROS 包和 Cannelloni 网桥。若权重合并或校验失败，请重新用空目录克隆，勿混用旧文件。
- `--check loco` 核对[原配置](src/jljwholebody_deploy/config/deploy.yaml)和原生 ONNX 加载。确认 `input=490 output=29` 和 `hardware was not opened`。
- `--check stick22000` 依次执行原 22000 预检和 launch 检查。预检核对普通 CAN 和 CAN FD 收发、配置、29 轴映射、并联反馈、手柄输入、接管补偿、再次起停和异常处理。末尾应见 `PASS stick 22000 offline preflight`。预检会模拟故障退回 passive，也会故意等待约 15 秒以测试拒绝使能。只在离线自测中预期这些提示。
- 其中 `--launch-check` 通过实际 ROS launch 加载节点。核对 `stick_22000`、`2300 frames at 50 Hz`、`shadow=true`、`hardware was not opened` 和进程正常退出。另一个 490 维 ONNX 属于保留的 loco。手柄策略为 930 维历史、680 维参考、29 维输出。
- 最后一行只复核仓库内的七份结果表，应为 44/44、44/44、18/18、33/33、3/3、15/15、1/1。[重新计算闭环仿真](offline/stick22000_fixed/README.md)另需实验室的模型和初态。任何失败都先保留 `log/preflight.*`、`log/stick-launch.*` 和提交号，不要带故障试机。

上述命令只核查已有程序、配置和模型。新入口的按键隔离还需在无动力环境下验证，包括两种正确组合键、另一套组合键、混按后逐个松开、过早按键和手柄断线。未验证前不要使用 `--live`。

<a name="inputs"></a>

## 2. 每轮都做 · 断开电机动力，依次检查 A、B、C

1. 确保机器人有独立防跌支撑、硬件急停和现场监护。先断开电机动力，按实验室流程验证急停。确认没有旧 deploy、真实 bringup、ros2_control 或其他进程占用总线、手柄和 IMU。
2. 按本轮选择的 [loco 电机配置](src/jljwholebody_hardware/config/dm_motor_whole_body.yaml)或 [22000 电机配置](src/jljwholebody_deploy/config/motors_22000.yaml)逐轴核对型号、CAN 通道、ID、方向、零位和固件 MIT 编码范围。对 22000 版，确认四个 4340 踝电机的配置为速度 ±10 rad/s、力矩 ±40 N·m，腰部并联电机 MIT 力矩为 ±30 N·m。**额定或峰值力矩不能证明固件编码量程相同。** 量程不符会改变指令和反馈，未核实时不要使能。
3. 在水平地面确认两脚贴地、机身水平、IMU 安装方向、角速度单位（rad/s）和轴符号。用 `ls -l /dev/input/by-id/*event-joystick` 和 `ls -l /dev/serial/by-id/` 核对设备身份和权限。`/dev/dm_imu` 是实验室别名，[示例 udev 规则](src/dm_imu/config/99-dm-imu.rules)只匹配特定序列号，构建不会自动安装。若无此别名，在创建试验目录时填写已核实的串口路径。驱动启动时会向该串口发送配置指令。

**肩部 yaw 须单独核对。** [底层 4340P 的 MIT 默认速度编码](src/jljwholebody_hardware/include/jljwholebody_hardware/dm_motor_types.hpp)为 ±10 rad/s。若上位机读到 `VMAX=20`，先核实固件和实际编解码范围。YAML 中 `max_output_speed: 20` 不能证明协议量程一致。不要靠切换策略或屏蔽反馈绕过问题。

### 2.1 A · 识别设备并创建本轮目录

```bash
cd "$HOME/jlj-stick-22000" || exit
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ls -l /dev/input/by-id/*event-joystick
ls -l /dev/serial/by-id/
ls -l /dev/dm_imu
ros2 node list
pgrep -af 'jljwholebody_deploy_node|ros2_control_node|controller_manager|dm_imu_node|joystick_node|cannelloni' || true
ip -br addr
df -h "$HOME"
```

将下方四个值换成现场核实的手柄、IMU、专用网卡和 LinkX 地址。示例使用 UDP 14000–14003。不要通过换 ROS 域绕开其他控制器。确认磁盘有足够空间。

```bash
JOY='/dev/input/by-id/请换成实际手柄-event-joystick'
IMU='/dev/dm_imu'
NET='enp8s0'
LINK='192.168.1.157'
bash tools/new_trial.sh "$JOY" "$IMU" "$NET" "$LINK"
```

[建目录脚本](tools/new_trial.sh) 检查路径、权限、网卡名和地址格式，保存提交号、Git 状态、两份配置和本轮环境。它不会连接电机，也无法确认设备型号。每轮只建一次。**必须看到新的「本轮数据目录」再继续。** 建立失败时 `current.bash` 可能仍指向上一轮。后续 A、B、C 加载时打印的 `R` 必须相同。上一轮完全结束并封包后，下一轮再从 2.1 开始。

### 2.2 A · 单独开手柄，保持运行

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 run jljwholebody_joystick joystick_node --ros-args -p "device_path:=$JOY"
```

### 2.3 B · 单独开 IMU，保持运行

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 run dm_imu dm_imu_node --ros-args -p "port:=$IMU" -p baud:=921600
```

### 2.4 C · 检查输入

```bash
source "$HOME/jlj-tests/current.bash" || exit
ros2 topic info /joy
ros2 topic info /imu/data
```

每个话题应只有一个可信发布者（`Publisher count: 1`）。为 0 或大于 1 时先排查设备和重复节点。检查时电机动力仍断开。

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

上述输入检查在创建电机管理器之前退出。它不能验证手柄无线链路是否会冻结在上次输入，也不能证明 IMU 标定准确。**完成后，在 A 和 B 各按一次 Ctrl+C，停止两个单独运行的输入节点。** 现场启动器会自己启动两者。

C 再核对一次。话题消失或发布者为 0 才能继续，话题已消失时可能提示 `Unknown topic`。

```bash
ros2 topic info /joy
ros2 topic info /imu/data
ros2 node list
```

<a name="live"></a>

## 3. A 等待确认 → B 录包 → C 监视 → 回到 A

### 3.1 A · 检查网桥，暂不使能

仅限完成第 2 节且现场负责人确认允许的场地。先检查已有网桥和端口。

```bash
source "$HOME/jlj-tests/current.bash" || exit
modprobe -n vcan
ip route get "$LINK"
for f in /tmp/cannelloni_vcan{0..3}.pid; do
  if test -f "$f"; then echo "$f"; ps -p "$(cat "$f")" -o pid,args; fi
done
sudo ss -lunp | grep -E ':1400[0-3]([[:space:]]|$)'
```

路由中的 `dev` 必须指向机器人专用网卡。首次启动端口应空闲，最后一条无输出正常。网桥脚本会按旧 PID 文件停止进程。若有旧 PID 指向无关程序、已运行的网桥、端口冲突或缺少 vcan 模块，先让现场负责人处理。确认无冲突后才执行下一段。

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

确认四路均为 `vcan`、标志含 `UP`、MTU 为 72，四个网桥进程存活，`vcan0` 到 `vcan3` 的 PID 依次对应本机 UDP 14000 到 14003，远端 IP 和端口正确。**新入口检查接口 UP 和 MTU，网桥进程存活不能证明电机通信正常。** 任一路不符都不要使能。

### 3.2 A · 运行启动器，先停在确认提示

仅在完成上述验证、29 轴反馈稳定、配置与硬件一致且现场负责人允许后执行。核对防跌、硬急停与监护，清空活动区域。运行后按提示输入 `loco` 或 `stick22000`，不要同时开两个窗口启动。**看到 `LIVE-LOCO` 或 `LIVE-22000` 确认提示时先不要输入，保持 A 在前台，转到 B。** 如果选错，取消并新建一轮。

```bash
source "$HOME/jlj-tests/current.bash" || exit
set -o pipefail
read -r -p '本轮策略（loco 或 stick22000）> ' POLICY
bash tools/one_policy.sh --live "$POLICY" "$JOY" "$IMU" "$R" 2>&1 | tee -i "$R/live.log"
```

### 3.3 B · 先开始全程录包

```bash
source "$HOME/jlj-tests/current.bash" || exit
test -s "$R/selected_joy_topic" || { echo '先等 A 显示确认提示'; exit 1; }
cat "$R/selected_joy_topic"
bash tools/record_handoff.sh "$R"
```

确认显示的话题和策略与 A 相同，看到 `Recording...` 后保持运行，勿按空格暂停。此时正式节点尚未启动，尚未订满话题正常。若启动失败，**不要在 A 确认**。[录制器](tools/record_handoff.sh) 使用[匹配 IMU 和模式的 QoS](tools/handoff_qos.yaml)，拒绝覆盖已有录包。手柄十字键和状态中的 `recording=off` 只涉及旧版内置录制器，外部录包以 B 为准。

### 3.4 C · 监视状态并保留完整日志

```bash
source "$HOME/jlj-tests/current.bash" || exit
PYTHONUNBUFFERED=1 ros2 topic echo /deploy/status std_msgs/msg/String --full-length | tee -i "$R/status.log"
```

节点启动前没有输出正常。保留消息类型和 `--full-length`，避免省略末尾的 `danc_shadow`、`stick_phase` 等字段。

### 3.5 回到 A · 仅在现场保护就绪后确认

核对三个终端打印的本轮目录完全一致。确认 B 正在录制、C 正在等待，所有按键松开、左杆回中、机身水平静止，支撑机构能承重。**只有现场负责人同意后**，在 A 的提示处按所选策略手动确认。原行走输入 `LIVE-LOCO`，SuperMimic 输入 `LIVE-22000`。**此后程序会尝试使能电机，初始 passive 支撑弱。** 启动器自行启动手柄和 IMU，勿另开同名节点。

两种选择都先运行同一个 `stick_inputs_only` 输入检查。它退出后才启动所选配置的控制节点。看到探测节点正常退出并不代表整个程序已结束。

- **loco** 使用原 `deploy.yaml` 和原电机表，控制节点启动即按原流程尝试使能。没有 22000 版的逐轴输入复核。
- **stick22000** 保留 CAN 预热和逐轴输入复核。最多等待 15 秒，要求连续 0.5 秒输入有效、倾角约 5° 以内、角速度不超过 0.25 rad/s。异常中止并尝试失能。此配置中 loco 保持 shadow。

操作手柄前逐项确认，任何一项异常都先按现场流程安全中止。

- **B** 出现 `All requested topics are subscribed` 或逐个确认 `Subscribed to topic` 已覆盖全部 8 个话题（`selected_joy_topic` 中的手柄话题、`/imu/data`、`/imu/status`、`/deploy/joint_states`、`/deploy/mode`、`/deploy/status`、`/deploy/errors`、`/rosout`）。
- **C** 持续收到 `mode=passive`、`faults=0`，手柄、IMU 和电机反馈正常且持续更新。发现 `stale`、`motor startup blocked` 或异常摆动，不要反复尝试使能。

<a name="gamepad"></a>

## 4. 只执行本轮所选策略的操作

先回中，按 **A + LT**，随后全部松开。看到 `mode=fixed` 后至少等 **5 秒**，确认身体静止、双脚着地、两杆回中、状态持续更新且无故障。第一次只观察接管，尤其注意前 2 秒，不推杆。

[按键过滤](tools/one_policy_pad.py)只在收到 `fixed` 模式及近期正常状态后放行本轮组合键。按错行走组合键、同时按 A 和 X 或过早请求行走时，请完全松开 A、X、LB、RB、LT，回中后重新操作。A + LT、A + LB 仍由原程序处理，不要混按。手柄过滤不会拦截摇杆本身，程序不支持在行走中直接换策略。

### 4.1 只选了 loco 时

按 **A + RB** 并松开。核对 `mode=loco`、`shadow=false` 和 `faults=0`，确认站姿和反馈正常。左杆控制前后及横移，右杆水平控制转向。双杆回中请求零速度。此模式没有 SuperMimic 的 `stick_phase`，不使用 RB + X。结束时直接看[第 5 节](#finish)。

### 4.2 只选了 stick22000 时

**保留 22000 步原权重和按键。** 这版在固定站姿过渡时用俯仰角速度减晃，接管时让策略更早参与平衡。行走中用接管时的朝向做小幅航向修正。它不测量实机的平面位置，仍可能向一侧走偏。

**下表从进入固定站姿开始，已经在 fixed 时无需重复按 A + LT。两段等待分别计时。** 进入 `fixed` 后先等站姿过渡结束，按 RB + X 成功切换后还要等策略就绪。

本版 SuperMimic 的模式名是 **`danc`**。在 `/deploy/status` 里确认 `mode=danc` 和 `danc_shadow=false`，同一行的 `shadow=true` 属于旧 loco。本轮 A + RB 被过滤。每次只按一组组合键，用完全部松开。

| 操作 | 预期状态和继续条件 |
|---|---|
| 1. 左杆回中，按 **A + LT**，随后全部松开 | LT 读数至少 0.5。看到 `mode=fixed` 后等满 **5 秒**，确认双脚着地、身体静止、反馈正常。 |
| 2. 保持回中，按 **RB + X** 并松开 | 确认 `mode=danc` 和 `danc_shadow=false`。前 1 秒平滑接管，前 2 秒重点观察腰踝和俯仰。首次只做接管，不推杆。 |
| 3. 继续回中，等 `stick_phase=ready` | 从接管开始另等约 **5 秒**，还需连续 25 帧回中并稳定。以状态为准，勿提前顶住摇杆。 |
| 4. 确认有足够空间后，**左杆前推并保持** | 有效前进量达到 0.35 后进入 `walk`。看 `joy_cmd` 的第一项，向前为正。 |
| 5. **松杆回中并保持** | 前进量低于 0.15 请求收步，可能先等 `stop_queued`，再到 `braking`、`stopped`。等到 `ready_stopped` 才能再次推杆。 |
| 6. 再次前推并保持 | `restart_transfer` 过渡约 2 秒，再进入 `walk`。无需再次按 RB + X，留出向后调整的空间。 |

按 RB + X 时会重新检查 IMU。消息接收后已超过 40 ms、倾角大于约 5° 或角速度大于 0.25 rad/s 时保留 fixed，拒绝切换。先确认机身稳定和传感器正常，再松开组合键重新按。若仍在摆动，按现场规程中止，不要靠反复按键尝试接管。

### 先确认接管与长站

首轮只做表中 1–3 步，在防跌保护下回中观察 30 秒。出现异常立即中止。站立通过后按第 5 节结束并保存记录。下一轮从 2.1 开始，重复接管并确认稳定，经现场负责人确认后才继续第 4–6 步。

[33 组长站测试](offline/stick22000_fixed/README.md)均完成两次起停。这组测试的前两秒最大平面位移为 6.25 cm，另一组 44 项接管时扰动测试的最大值为 9.68 cm。标准姿态连续前推 30 秒至收步后的最大横偏为 32.4 cm。这 33 组中，首次松杆后最长用了 5.16 秒才重新就绪。实机可能需要更多时间和空间。松杆后等到 `ready_stopped` 再推，紧急情况按现场急停规程处理。

30 秒是现场测试的观察时长，正常起步由就绪状态决定。首次站立补偿会在就绪后逐渐稳定髋膝，推杆后用 0.6 秒退出。再次停稳后沿用收步姿态。俯仰修正以平地双脚贴地为前提。左右腿推算结果一致也不能证明两脚都受力，坡面、单脚悬空或防跌装置提起机身时不要推杆。

观察 `/deploy/status` 的 `stick_pitch_bias_deg` 和 `stick_feedback_ms`。前者是加在策略观测上的俯仰补偿量，最大绝对值为 2°，收步时逐渐退出。后者是两腿 12 个电机反馈中最短的接收后等待时间，用于判断是否整组腿部反馈都晚到。它不包含接收前的链路延迟。任一电机反馈超出 10 ms 的保护仍独立生效。接管期间发现持续摆动、脚底滑动或姿态异常，按现场规程中止。

### 按了没反应，先看当前状态

- 仍为 `fixed` 时，确认过渡已结束、左杆已回中、手柄数据在更新。松开所有按键再按一次 RB + X。一直按住不会在等待结束后自动切换。
- 停在 `standing` 或 `stopped` 时，保持回中并检查 IMU 和关节速度。就绪要求倾角约 5° 以内、机身角速度不超过 0.25 rad/s、各关节速度绝对值不超过 0.20 rad/s。
- 检查 `stick_gate`。`settling` 表示等待稳定，`neutral_required` 表示需要回中，`tilt`、`gyro`、`joint_speed` 分别表示原始倾角、机身角速度或关节速度超出起步条件。保持回中，检查支撑、传感器和姿态，勿用偏置或改限值强行起步。
- 起步准备的前约 0.8 秒就松杆会取消起步，回到 `standing` 后等 `ready`。在 `restart_transfer` 中松杆并保持回中，过渡结束也会回到 `standing`。状态每秒发布一次，短暂阶段可能看不到。
- 在 `stop_queued` 阶段重新前推会取消排队收步。要停就保持回中。出现故障并转入 `passive` 时仍可能有电机输出，按现场规程中止并检查，勿反复切换。

**松杆会继续走一段，不能当急停。** 18 个指定松杆场景首次确认停稳用时 2.40–2.94 秒，最远净移约 28 cm。其他起步相位单等制动入口就可能达 3.74 秒。上述数据不能作为安全距离。出现后仰、蹬地、异常振荡、反馈中断或失控时，按现场急停与防跌规程中止。A + LB 进入 passive 会降低支撑，不能代替硬件急停。

<a name="finish"></a>

## 5. 正常结束按 A → C → B 的顺序

**如已失稳或出现危险，先执行现场硬件急停和防跌规程，隔离危险动力。** 安全后再处理终端，记下急停时间与看到的现象。松杆、A + LB、Ctrl+C 都不能替代硬件急停。

1. **A** 正常结束先松杆，确认站稳。支撑装置承重后按 **A + LB** 进入 `passive`。在 A 按 Ctrl+C，检查退出日志，按现场流程逐轴核实失能，未确认前不要撤支撑。`passive` 本身不表示已失能。
2. **C** 在控制程序安全退出后按 Ctrl+C，保留 `status.log`。
3. **最后在 B 按一次 Ctrl+C**，等到封包、`ros2 bag info` 和[离线提取程序](tools/extract_handoff.py)运行结束。不要连按或直接关窗口。后台网桥不会随 A 的启动器退出。按实验室流程核对并关闭本轮网桥，勿批量终止其他进程。不要在控制实机时运行 `ros2 bag play`。

<a name="data"></a>

## 6. B · 核对每次切换前后各两秒

两套策略都沿用目录名 `$HOME/jlj-tests/22000_日期_时间_随机后缀`，以本轮配置和话题判断所选策略，在当前终端可用 `echo "$R"` 查看。成功封包后查看以下文件。

| 位置（相对本轮目录） | 用途 |
|---|---|
| `bag/`、`bag-info.txt`、`recorder.log` | 原始 SQLite3 录包、各话题计数、录制过程。没有故障时 `/deploy/errors` 可以为 0 |
| `live.log`、`status.log`、`bridge.log` | 启动与模式变化、完整状态和网桥配置 |
| `commit.txt`、`git-status.txt` | 本轮代码版本和工作区状态 |
| `selected_deploy.yaml`、`selected_motors.yaml`、`selected_joy_topic` | 本轮选用的配置、电机表和手柄话题。建目录时另存的 22000 文件不代表本轮选择 |
| `handoff_*/all_events.csv` | 全程模式、控制状态、错误、IMU 状态与 ROS 日志。切换被拒绝时优先看这里和 `live.log` |
| `handoff_*/switch_01/summary.txt` | 第一次有效切换的零点、覆盖范围、各流帧数与最大间隔。后续切换顺序编号 |
| 同目录的 `imu.csv`、`joints.csv`、`joy.csv`、`events.csv` | 姿态与角速度、29 轴逻辑反馈、摇杆与按键、模式和故障事件 |

零点取 `/deploy/mode` 相邻的 `fixed → loco` 或 `fixed → danc` 中目标模式的**录包接收时间**。仅按键或出现日志均不计作切换。手柄表记录经过过滤、交给控制节点的消息，原始物理按键可能不同。旧版 `/joy` 包仍按 `danc` 提取。`dt_s` 从 −2 到 +2 秒，负数在切换前。`bag_ns` 为接收时间，`source_ns` 仅保留消息自带时间戳。模式消息无源时间，无法据此确定第一帧电机指令的硬件时刻。

关节反馈约 100 Hz，`effort` 为逻辑关节力矩。`/deploy/status` 约 1 Hz，可能漏掉短状态。当前话题不提供逐帧策略目标、原始并联电机指令、端到端反馈延迟或世界坐标位移。建议在安全区固定侧面相机，让双脚和躯干入镜。

**B 检查并打包。** 等所有写入结束再执行。完整压缩包可能包含设备信息和本机日志，仅私下交接，勿提交公开仓库。

```bash
echo "$R"
find "$R" -name summary.txt -print -exec cat {} +
grep -E 'Mode transition:|Stay in fixed|Center the stick|feedback older|blocked|ERROR|FATAL' "$R/live.log" | tail -40
(umask 077 && test -d "$R" && test ! -e "$R.tar.gz" &&
  tar -czf "$R.tar.gz" -C "$(dirname "$R")" "$(basename "$R")" &&
  tar -tzf "$R.tar.gz" >/dev/null && echo "已保存 $R.tar.gz")
```

**异常和重试**

- 退出码 `0` 表示窗口已导出且未触发下述缺失检查，不代表接管安全。`2` 表示没有录到有效切换，保留整包和事件表。`3` 表示有窗口但数据不完整，例如缺流、距窗口边界超过 50 ms、相邻接收间隔超过 100 ms、29 轴字段不齐或姿态无效。这里的时间阈值只检查录包覆盖。
- 退出码 `1` 或没有正常封包时，保留整个目录，包括 `.db3`、`-wal`、`-shm` 和日志。仅在副本上恢复。提取器只支持已经停录、未分卷的 SQLite3 包。
- **可选**，在 B 单独重新提取当前轮。每次都新建输出目录，不覆盖先前结果，不发布 ROS 消息。分析旧轮时，把命令最后的路径换成对应的 `bag` 目录，勿加载别人发来的环境脚本。

```bash
cd "$HOME/jlj-stick-22000" || exit
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B tools/extract_handoff.py "$R/bag"
```

## 7. 其他故障定位

两套策略的按键隔离只在 [one_policy.sh](tools/one_policy.sh) 中生效。原 [stick_22000.sh](tools/stick_22000.sh) 保留供预检使用，下列 `STICK_*` 诊断针对 22000 版。该版使用[独立 YAML](src/jljwholebody_deploy/config/deploy.stick_22000.yaml)、[策略目录](src/jljwholebody_deploy/config/policies/supermimic/stick_22000)及原 loco 站姿坐标。不要手改 shadow、力矩范围或禁用补偿。模型与反馈控制互相配套。配置或代码有改动须重建、重跑验收。

- `Wrong overlay` 时换新终端，退出 Conda 并重建本仓库。不能复用旧的 build/install。
- `motor startup blocked` 时核对重复发布者、手柄回中、时间戳、IMU 方向及输入频率。运行期间注意 `/deploy/errors` 和 `~/.jljwholebody/deploy_errors.log`。
- `Stick feedback older than 10 ms` 表示反馈已超过补偿验证范围。按现场规程中止，保留本轮记录，在已确认失能后另做[静态通信检查](#bench22000)。检查总线、线程调度、控制机负载和丢帧。不要放宽阈值继续试走。
- 回退时先确认断电和控制进程退出。保留故障日志、版本号和现场数据，再换回已验证的整套工作区。不要混用两版模型、配置和驱动。

### 7.1 启动中止诊断

现场中止后先按安全规程处理，确认动力隔离后再查看本轮日志。不要为复现报错反复使能。

```bash
source "$HOME/jlj-tests/current.bash" || exit
grep -E 'STICK_WAIT|STICK_ABORT|Enable failed|failed to disable|warmup incomplete' "$R/live.log"
```

- `STICK_WAIT` 表示正在等待连续 500 ms 的合格输入。启动时瞬间没有发布者可以恢复。超时看 `STICK_ABORT stage=wait` 中的最后一次拦截。
- 逐轴检查中止时，`reason` 是第一个不满足的条件。`check_ros_ns` 是检查附近的 ROS 时间，最终日志还要等退出清理才会打印。`completed` 是已完成步骤数，`axis_index` 从 0 开始，`previous_ms` 是上一步总耗时。输入检查在该轴命令之前，不能据此判定该轴损坏。若为 `motor_feedback`，则该轴命令已经尝试，详情看同一行结尾。
- `joy_source_age_ms` 和 `imu_source_age_ms` 表示回调处理时消息头已经过期或时间超前。`callback_age_ms` 表示距离最近有效回调的时间。还会区分发布者数量、缺帧、按键、摇杆、四元数、倾角和角速度。清理时若出现 `disable: no feedback received`，不能确认对应电机已失能。

### 7.2 离线复测单轴等待和手柄超时

逐轴启动时，驱动收到首个匹配的状态帧就返回。状态不符或故障会立即失败。没有有效反馈时，仍按原来的单轴 100 ms 超时和 64 帧上限处理，不跳过缺失的电机。内核接收时间戳用于排除发命令前已经到达主机的旧帧。协议没有事务序号，无法据此识别仍在网桥中延迟的同 ID 回包。手柄 100 ms、IMU 40 ms 的启动检查和运行时保护保持不变。

下面的脚本分两步测试。先把驱动接到进程内的 Unix 套接字对，模拟 2 ms 回包，测量 29 次等待。再向随机命名的本机话题发送回中手柄和直立 IMU，让已构建的部署节点逐轴模拟等待。节点使用 `stick_inputs_only`，在创建电机管理器前退出。

```bash
# 在已构建的仓库根目录运行。不启动真实手柄、IMU 或电机节点。
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
/usr/bin/python3 -B tools/diagnose_startup_timing.py
```

可选用已结束的 SQLite 录包复测。在上述 Python 命令后追加 `--bag-db 文件.db3 --start-ns 起始时间戳`。选一段手柄回中、IMU 稳定的 5 秒窗口，用录包接收时间的纳秒整数指定起点。脚本只读取该窗口的本轮手柄话题（兼容旧 `/joy`）和 `/imu/data`，整体平移时间戳后在随机测试话题上重放，不向原话题发布。

每组测三次。0 ms、实测最大等待向上取整和 10 ms 组应通过 29 轴及末尾复核。99 ms 组模拟旧阻塞，可能出现 `STICK_ABORT reason=joy_source_age_ms=...`。这里的 `drive=0` 表示模拟，结果随主机调度变化。通过仅说明本次输入时序检查通过，无法确认真机 CAN 回包、失能状态或是否可以上机。

### 7.3 普通 CAN 和 CAN FD 的离线检查

在仓库根目录运行以下命令。测试使用进程内的 Unix 套接字对，不连接网桥，不启动 ROS 节点。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B tools/diagnose_startup_timing.py --driver-only
```

看到 `PASS isolated CAN driver tests` 表示模拟收发、帧格式、配置优先级和超时检查通过。驱动按单台电机、所在接口、全局默认值的顺序读取 `use_can_fd` 和 `bitrate_switch`。普通 CAN 最多 8 字节，不启用 BRS。CAN FD 最多 64 字节，按配置选择是否切换数据段速率。两种回包都按实际帧格式解析。控制命令只按选定格式发送一次，超时后不会换格式重发。

22000 版[发布配置](src/jljwholebody_deploy/config/motors_22000.yaml)仍为四路 CAN FD + BRS。左右肩 yaw 各自位于 `vcan0` 和 `vcan1`，电机 ID 均为 `0x03`，预期反馈 ID 均为 `0x13`。读寄存器时，请求仲裁 ID 为 `0x7FF`，目标地址在数据区。核对回包时必须同时匹配通道、仲裁 ID 和数据内容。其他通道出现 `0x13` 不能代替肩部反馈。若网卡入站抓包已缺少对应回包，需继续核对网桥各通道接收规则、实际总线和电机参数。缺少任何一轴的有效反馈时请停止启动，勿绕过保护或复用旧帧。

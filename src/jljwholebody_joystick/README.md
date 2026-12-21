# jljwholebody_joystick

> 首次部署按[仓库首页](../../README.md)操作。下面的独立节点用于输入检查，实机启动前必须退出，避免重复发布 `/joy`。

`jljwholebody_joystick` 是 JLJ 全身机器人的手柄输入包。它通过 Linux `evdev`
读取飞智类手柄，并发布标准 `sensor_msgs/msg/Joy` 消息。

## 输出

- 可执行文件：`joystick_node`
- 节点默认名称：直接 `ros2 run` 时为 `jljwholebody_joystick`，随 launch 启动时为 `joystick`
- 默认话题：`/joy`
- 消息类型：`sensor_msgs/msg/Joy`
- 默认发布频率：`50 Hz`

手柄未连接时输入节点会定期尝试重连。22000 步实机启动需要有效、回中的手柄输入，未连接时不要尝试使能。

## 主要代码

| 文件 | 功能 |
| --- | --- |
| `jljwholebody_joystick/joystick_node.py` | 设备发现/重连、evdev 事件归一化及 Joy 消息发布 |
| `launch/joystick.launch.py` | 手柄节点的独立 launch 和参数入口 |

## 依赖

```bash
sudo apt install python3-evdev
```

如果当前用户无法打开设备，将用户加入 `input` 组，然后注销并重新登录：

```bash
sudo usermod -aG input "$USER"
```

## 构建

```bash
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select jljwholebody_joystick
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
```

## 单独运行手柄节点

自动检测只适合单个兼容手柄。多个设备匹配时需指定实际设备路径。

```bash
ros2 launch jljwholebody_joystick joystick.launch.py
```

指定输入设备：

```bash
ros2 launch jljwholebody_joystick joystick.launch.py \
  device_path:=/dev/input/event15
```

按设备名匹配：

```bash
ros2 launch jljwholebody_joystick joystick.launch.py \
  device_name_contains:=Flydigi
```

修改话题、死区或发布频率：

```bash
ros2 launch jljwholebody_joystick joystick.launch.py \
  joy_topic:=/joy \
  deadzone:=0.08 \
  publish_rate:=100.0
```

## 随 Bringup 启动

主 bringup 默认启动手柄节点：

```bash
ros2 launch jljwholebody_bringup bringup.launch.py use_mock_hardware:=true
```

关闭手柄节点：

```bash
ros2 launch jljwholebody_bringup bringup.launch.py \
  use_mock_hardware:=true \
  use_joystick:=false
```

在 bringup 中选择手柄：

```bash
ros2 launch jljwholebody_bringup bringup.launch.py \
  use_mock_hardware:=true \
  joystick_device_name:=Flydigi
```

## SuperMimic 手柄映射

[单策略启动器](../../tools/one_policy.sh)在现场模式下启动输入节点。[完整操作与异常处理](../../README.md#gamepad)以仓库首页为准。按键分组操作，每组按完全部松开。下表对应[专用配置](../jljwholebody_deploy/config/deploy.stick_22000.yaml)中的 `deployment.joystick`。

| 操作 | 22000 步手柄版行为 |
|---|---|
| A + LT | LT 至少 0.5，进入 `fixed` 后等满 5 秒并确认站稳 |
| 左杆回中，RB + X | 从 `fixed` 进入 SuperMimic，模式名为 `danc`。继续回中等待 `stick_phase=ready` |
| 左杆前推并保持 | `axes[1]` 为负，`joy_cmd` 第一项达到 0.35 时起步。只支持直行 |
| 松杆回中 | 前进量低于 0.15 请求收步。正常收步后等 `ready_stopped` 再推。起步准备时提前取消则等 `ready` |
| A + RB | 仅在选择 loco 的轮次有效 |
| A + LB | 进入低增益 `passive`，支撑减弱，电机可能仍有输出。不能替代硬件急停 |

下方的轴表描述手柄原始消息。此版没有转向、后退、横移或连续调速功能。

## 参数

| Parameter | Default | Description |
| --- | --- | --- |
| `joy_topic` | `/joy` | Topic used to publish `sensor_msgs/msg/Joy`. |
| `device_path` | empty | Exact Linux input path, such as `/dev/input/event15`. Empty means auto-detect. |
| `device_name_contains` | empty | Optional case-insensitive substring used to match the input device name. |
| `deadzone` | `0.10` | Deadzone for stick axes. Trigger axes use an additional small zero threshold. |
| `publish_rate` | `50.0` | Joy message publish rate in Hz. |
| `reconnect_period` | `2.0` | Seconds between reconnect attempts when no controller is connected. |
| `frame_id` | `flydigi` | Header frame id for published Joy messages. |

## 摇杆映射

| Joy field | Control |
| --- | --- |
| `axes[0]` | Left stick X |
| `axes[1]` | Left stick Y |
| `axes[2]` | Right stick X |
| `axes[3]` | Right stick Y |
| `axes[4]` | LT |
| `axes[5]` | RT |
| `axes[6]` | D-pad X |
| `axes[7]` | D-pad Y |

摇杆轴归一化到 `[-1.0, 1.0]`，LT 和 RT 归一化到 `[0.0, 1.0]`。

## 按键映射

| Joy field | Button |
| --- | --- |
| `buttons[0]` | A |
| `buttons[1]` | B |
| `buttons[2]` | X |
| `buttons[3]` | Y |
| `buttons[4]` | LB |
| `buttons[5]` | RB |
| `buttons[6]` | SELECT |
| `buttons[7]` | START |
| `buttons[8]` | L3 |
| `buttons[9]` | R3 |

`buttons[10]`～`buttons[15]` 为保留位，当前保持为 `0`。

## 检查发布数据

在另一个终端中使用与发布节点一致的 ROS 环境。

```bash
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /joy --full-length
```

或只查看话题频率：

```bash
ros2 topic hz /joy
```

## 故障排查

列出 Linux 输入设备：

```bash
ls -l /dev/input/
ls -l /dev/input/by-id/
```

如果节点输出 `Waiting for joystick controller...`，检查手柄是否已配对、开机并显示在
`/dev/input/` 下。

如果节点无法读取设备，检查权限：

```bash
groups
ls -l /dev/input/event*
```

如果连接了多个手柄，设置 `device_path` 或 `device_name_contains`，确保机器人总是
选择预期设备。

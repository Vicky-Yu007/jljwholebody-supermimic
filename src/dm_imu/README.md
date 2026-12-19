# dm_imu

DM IMU 串口驱动。节点配置并解析设备数据，发布 `sensor_msgs/msg/Imu`，供全身
部署策略使用。底层串口访问由工作空间内的 `serial` 包提供。

## 主要代码

| 文件 | 功能 |
| --- | --- |
| `src/imu_driver.cpp` | ROS 2 参数、串口配置和消息发布 |
| `src/imu_stream_parser.cpp` | IMU 字节流分帧与字段解析 |
| `src/bsp_crc.cpp` | 设备协议 CRC 校验 |
| `src/test_imu.cpp` | `dm_imu_node` 的进程入口 |

## 单独构建驱动

22000 步手柄版已一起构建此驱动。部署请按[仓库首页](../../README.md)操作。

```bash
cd "$HOME/jlj-stick-22000"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to dm_imu
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
```

## 仅检查 IMU

先核对 `/dev/serial/by-id/` 中的设备。`/dev/dm_imu` 是示例别名，只有规则与设备序列号匹配且已安装才会出现。驱动默认在启动时向串口发送配置指令，请确保路径指向正确的 IMU。

```bash
ros2 run dm_imu dm_imu_node --ros-args \
  -p port:=/dev/dm_imu \
  -p baud:=921600 \
  -p frame_id:=imu_link
```

默认发布 `/imu/data` 和 `/imu/status`；设置 `publish_pose:=true` 后还会发布
`/imu/pose`。设备规则文件为 `config/99-dm-imu.rules`。

[22000 步现场启动器](../../README.md#live)会根据输入的 IMU 路径启动此驱动。完成独立检查后先按 Ctrl+C 退出，确保没有第二个 IMU 节点占用串口或重复发布消息。实机运行请使用同一个已经核实的路径。

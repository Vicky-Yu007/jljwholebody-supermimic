# jljwholebody_deploy · SuperMimic 22000 步手柄版

**[从仓库首页开始部署](../../README.md)**。直接克隆即可获得策略、参考和配置。本文供调试时核对文件和状态，不需要另找训练仓库，也不用重新导出或激活模型。

本节点直接访问四路 SocketCAN。真实硬件 bringup、其他控制器和本节点不能同时控制电机。实机接管尚未验收，首次试机要有独立防跌支撑、硬件急停和现场监护。

## 唯一部署入口

按首页依次完成[构建和预检](../../README.md#install)、[输入检查](../../README.md#inputs)、[现场检查](../../README.md#live)和[手柄操作](../../README.md#gamepad)。使用 [stick_22000.sh](../../tools/stick_22000.sh) 启动。不要绕过启动器直接调用默认 launch，也不要修改 shadow 或使能开关。

已经构建过的同一版本，可在仓库根目录重新执行以下两项检查。两项均不打开机器人硬件。

```bash
bash tools/stick_22000.sh --check
bash tools/stick_22000.sh --launch-check
```

第一项末尾应见 `PASS stick 22000 offline preflight`，第二项应显示 `2300 frames at 50 Hz`、`shadow=true` 和 `hardware was not opened`。这是离线加载检查。物理仿真范围和复现条件见[接管与起停验收](../../offline/stick22000_fixed/README.md)。

## 加载的文件

| 文件 | 用途 |
|---|---|
| [deploy.stick_22000.yaml](config/deploy.stick_22000.yaml) | 500 Hz 控制、50 Hz 策略、手柄、接管补偿和安全参数 |
| [motors_22000.yaml](config/motors_22000.yaml) | 物理电机、CAN 通道、ID 和 MIT 编码范围，现场逐轴核对 |
| [stick_22000](config/policies/supermimic/stick_22000) | `policy.onnx`、六份 `policy.onnx.data.partXX`、`goals.f32` 和 `profile.yaml` |
| [restore.sh](../../offline/stick22000_fixed/restore.sh) | 构建自动合并分卷为 `policy.onnx.data` 并检查 SHA-256 |
| [active.yaml](config/policies/active.yaml) | 保留的 loco 配置，提供原有坐标映射所需信息。不要切换或删除 |
| [并联机构](../jljwholebody_hardware/config/parallel_mechanisms.yaml) | 腰和左右踝的并联映射 |

手柄版策略输入为 930 维历史观测和 680 维参考，输出为 29 维动作。参考共 2300 帧，包含行走、按相位收步和再次起步片段。日志中另一个 490 维输入属于保留的 loco。现场不需要运行策略打包脚本或编辑 `active.yaml`。

## 状态核对

只有在[现场检查](../../README.md#live)全部完成后，才按首页流程尝试接管。先用 A + LT 进入 `fixed`，松开按键，等满 5 秒并确认站稳。左杆回中，再按 RB + X 并松开。确认 `mode=danc` 和 `danc_shadow=false`，继续回中等到 `stick_phase=ready`。首次接管只观察站立。

之后的行走试验中，左杆前推并保持，松杆后等待 `ready_stopped` 再推。停住后仍由手柄策略维持姿态。起步准备阶段提前松杆可能返回 `standing`，此时等 `ready`。A + RB 会进入旧 loco，不能用来启动手柄策略。松杆收步和 A + LB 都不能替代硬件急停。

在另一个已加载 ROS 和当前工作区环境的终端运行下列命令，保留 `--full-length` 才能看到完整的阶段字段。

```bash
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /deploy/status --full-length
```

| 话题 | 说明 |
| --- | --- |
| `/deploy/mode` | 当前 `passive`、`fixed`、`loco` 或 `danc` 模式 |
| `/deploy/status` | 控制/策略循环和输入状态 |
| `/deploy/errors` | 部署故障与安全检查错误 |
| `/deploy/joint_states` | 29 个逻辑关节状态 |
| `/deploy/projected_gravity` | 用于策略的投影重力 |
| `/deploy/base_ang_vel` | 用于策略的角速度 |

## 对照源码

- [部署节点](src/jljwholebody_deploy_node.cpp)负责模式切换、控制循环、反馈和异常检查。
- [SuperMimic 推理](src/supermimic_policy.cpp)加载策略和参考。[手柄状态机](include/jljwholebody_deploy/stick.hpp)选择行走、收步及再起步片段。
- [接管补偿](include/jljwholebody_deploy/stick_takeover.hpp)和[反馈补偿](include/jljwholebody_deploy/stick_feedback.hpp)配合专用配置使用。
- [旧版调试说明](../../README.legacy.md)仅供维护原有功能。十字键录制只适用于旧 loco，手柄版现场记录请使用首页的 `ros2 bag record`。

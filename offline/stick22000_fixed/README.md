# 手柄版 22000 步 · MuJoCo 接管与起停验收

先按[仓库首页](../../README.md)完成构建和无硬件检查。本目录的命令不连接电机或 CAN，不依赖云端。物理仿真使用导出的 C++ / ONNX 策略、同一套手柄状态机、踝补偿函数、并联求解与 MIT 编解码。MuJoCo 驱动测试循环，无实际 ROS 线程调度、传感器或网桥。ROS 节点与输入链路另由预检覆盖。

## 本轮结果

|场景|通过数|准备期腰电机峰值 N·m|接管后腰电机峰值 N·m|接管后头两秒最大平面位移 cm|同期最大倾角|
|---|---:|---:|---:|---:|---:|
|[先扰动，再用 fixed 站 5 秒](fixed.csv)|44/44|25.13|20.76|6.72|6.30°|
|[从俯仰 −1° 站 5 秒，在接管时施加扰动](settled.csv)|44/44|6.65|26.10|13.16|10.42°|

位移和倾角从切入 SuperMimic 的瞬间计时，表中各列取该轮最大值，可能来自不同工况。两轮均保留 fixed 站立末态，再运行 37 秒。44 项覆盖 17 个初态或扰动条件、19 个延迟及传感误差条件、5 个 2–10 ms 反馈延迟、2 个行走中引入的延迟及 1 个踝阻尼对照。压力测试中的 60 ms 为策略状态或目标的人为延迟。实机电机反馈超过 10 ms 时补偿路径会拒绝输出。

- [判据](handoff_trial.py)要求按时完成、连续两段前进超过 0.30 m 和 0.50 m，再起步前进超过 0.30 m，两次收步检查窗口内平面速度小于 0.03 m/s。最终为 ready_stopped。另检查腰电机峰值低于 30 N·m、并联电机触顶计数与直驱触顶计数为零。
- [18 项松杆复测](release.csv)覆盖标准姿态、俯仰 ±4° 和每个姿态 6 个松杆时刻。首次松杆到确认停稳 2.40–2.94 秒，最大净位移 0.279 m。二次松杆确认停稳约 2.28 秒。停稳要求 ready_stopped 且最近半秒平面速度低于 0.03 m/s。数据只表示所测场景，不能当作最坏制停距离。
- [1100 个状态机松杆时刻](../../src/jljwholebody_deploy/tools/stick/test_stick.cpp)单测不计算物理制停。起步段等待进入制动最长 3.74 秒，进入第 423 帧后最长 0.60 秒。之后还有制动过程。
- 本轮没有并联电机饱和记录。踝关节空间 ±40 N·m 裁剪仍有触发，单个场景最多 1849 个轴采样。多轴会同时计数，不能视为连续饱和时长。并联位置解算最大误差约 0.071 rad。另见 audit_target_clamps 中的目标裁剪。实机需单独确认关节零位、力矩编码、反馈、温升、足底接触与急停。

## 复现步骤

仅核对仓库中的结果表可在根目录运行以下命令。

```bash
(cd offline/stick22000_fixed && python3 report_handoff.py)
```

重跑仿真需要实验室提供同一版 `model.mjb` 和 `init.npz`，对照 [SHA-256](assets.sha256)。二者不随公开仓库分发，实机运行也不读取它们。请使用可信的本地模型和本机编译库。仿真环境与 ROS 系统 Python 分开。

```bash
cd "$HOME/jlj-stick-22000"
python3.12 -m venv .venv-sim
export PYTHON="$PWD/.venv-sim/bin/python"
"$PYTHON" -m pip install -r offline/stick22000_fixed/requirements-sim.txt viser==1.1.1
bash offline/stick22000_fixed/check_handoff.sh "/实际路径/closed_loop"
```

脚本创建独立目录，打印 Audit directory。fixed.csv 和 settled.csv 各应为 45 行，release.csv 为 19 行，均包含表头。只使用本次构建、校验通过的目录，不要从别人发来的目录执行动态库。若自行安装 ORT，设置 ONNXRUNTIME_ROOT 到解压目录，不能指向 Python 包。

## 交互回放

在同一终端把下面参数换成上一步打印的实际目录。打开 [Viser](http://127.0.0.1:18096/)，终端保持运行。端口被占用可设置 VISER_PORT。

```bash
bash offline/stick22000_fixed/viewer.sh log/fixedcheck.XXXXXX
```

连接后先运行 5 秒 fixed，再自动切换到 SuperMimic。出现 ready 后点击推杆，点击松杆后等待 ready_stopped 再推。重置仿真会回到 fixed。这里用按钮模拟前推和回中，实际手柄的 A + LT 和 RB + X 由 ROS 节点处理。关闭时按 Ctrl+C。

## 对应的控制配置

- 手柄版保留 fixed 站姿目标，在双踝俯仰上用 0.2 秒平滑加入 −0.04 rad 并保持到接管。切换使用当时的实测角度，1 秒内平滑混合到策略目标。此时叠加起止值和斜率均为零的短暂偏置，0.5 秒时达到 −0.04 rad，1 秒时结束。见[共享函数](../../src/jljwholebody_deploy/include/jljwholebody_deploy/stick_takeover.hpp)。
- 500 Hz 控制，50 Hz 策略，动作裁剪 ±5。腰部阻尼 5，踝俯仰与侧倾阻尼分别为 2.5 和 1.25。逻辑关节和并联电机是两套不同坐标，分别检查限值。仿真通过只代表给定初态、模型与判据，不能证明真机一定稳定。

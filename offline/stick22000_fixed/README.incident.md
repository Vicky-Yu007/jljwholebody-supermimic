# SuperMimic 手柄版 22000 步 · 三次切换复盘

**仅供离线评审。** 保留 22000 步权重、2300 帧目标、观测顺序、动作尺度、手柄起停逻辑和 fixed 站姿。原行走策略 `loco` 仅用于对照。没有改变电机通信协议、反馈时限或安全阈值。真实 IMU 的安装部位和物理轴向尚未核实，10 ms 电机反馈超时的来源尚未查明。

## 现场究竟发生了什么

三次切换时左杆都在中位。原程序先出现关节目标限位，随后报告 `Stick feedback older than 10 ms` 并退回 `passive`。时间相对 `fixed → danc`，其中 `danc` 在本次录包中指 SuperMimic 手柄模式。

| 事件 | 首次记录到的目标限位 | 退回 passive |
|---|---|---:|
| 1 | 腰部侧倾，0.580 s | 0.778 s |
| 2 | 右踝俯仰，1.832 s | 2.038 s |
| 3 | 腰部侧倾，1.232 s | 1.447 s |

超时是退出原因。原录包缺少各电机的原始收帧时间，无法归因到某个肩部或某一路总线。`fresh=0/29` 只统计本轮控制周期开始后更新的反馈，不能据此推断 29 台电机同时离线。此次增加最旧的反馈名称、总线、快照时年龄和快照后耗时，保留每周期的超时检查。

## 姿态方向与接管负载

- 三份已关闭的 ROS 2 录包共 1,128,171 条 IMU 样本。按约 20 ms 间隔比较姿态增量和陀螺仪积分，原始 X、Y 轴有符号相似度在 −0.991 至 −0.953 之间，Z 轴在 +0.988 至 +1.000 之间。三份录包中的 850 个低动态一秒窗口提供了独立的加速度对照。按下面的方式修正姿态后，三份录包水平比力残差中位数分别从 0.264、0.744、0.139 降到 0.036、0.027、0.012 m/s²。该证据支持修正姿态解读，不能仅靠 IMU 自身确认传感器相对机器人的安装方向。
- 针对当前 DM-L1 的原始数据流，在 `deploy.stick_22000.yaml` 明确指定 `dm_l1_euler_xy_reversed`。仅在对应控制节点的接收端、安装变换与滤波之前，将 ROS 四元数 `(x,y,z,w)` 转为 `(−x,−y,z,w)`。保留原偏航和三轴角速度。公共驱动和 `/imu/data` 原始消息不变。若上游更换驱动或已修正姿态，切勿重复转换。
- 进入手柄策略之前，按 IMU 源时间比较重力方向变化与 `g × ω` 的积分。保留 50 个约 20 ms 的窗口。任一水平分量信号不足或方向不一致就留在 fixed，超过 10 ms 的断档会重置检查。不会自动试错翻轴。静止时可能无法判断方向，不要为通过检查而摇动机器人。
- 原有位置接管从实测关节角开始，位置误差接近零时容易丢掉静态支撑。现在按实测逻辑力矩和关节速度计算双腿与腰部 15 轴的初始偏置 `(τ + Kd × v) / Kp`，每轴不超过 0.14 rad 和半个逻辑力矩限值对应的偏置，160 ms 内平滑退完。保留原 1 秒接管过渡。
- 当踝俯仰负载超过位置补偿能力、且预测力矩和实测力矩同向时，前 60 ms 额外平滑过渡。起始参考负载不超过逻辑限值的 75%，权重按缺口连续变化。腰部偏航在 30 N·m 以上逐渐减小增幅，渐近上限 38 N·m，原 40 N·m 硬限制保留。腰部偏航和现场出现目标限位的腰部侧倾是两个关节。

用[原行走配置](https://github.com/jijiji999/jljwholebody-supermimic/blob/e984db42ea762a1a9ac0bade5a21ede06b9fca24/src/jljwholebody_deploy/config/deploy.yaml)和本版策略分别做首帧敏感度测试。固定关节、陀螺仪和中位命令，只改变重力水平分量的符号。三次初态中，原行走策略的腿腰目标最大差值分别为 0.47°、0.41°、1.08°，本版模型为 3.74°、1.81°、10.44°。这是过渡混合前的目标差值，不能当作关节实际摆动角度，也无法由此确定其他实机试验成功的原因。

### 双踝侧倾接管的专项复验

仅在从 fixed 进入 22000 步手柄策略并启用原有补偿时，左右踝分别记录切换前的逻辑侧倾力矩。在 ±40 N·m 的配置下，绝对值不超过 5 N·m 时沿用原 PD 输出，5 至 10 N·m 间平滑增加记录值的权重，上限为 65%。记录值限于 ±14 N·m，初始预测与实测方向不一致时不混合。前 10 ms 保持该权重，随后平滑减至 0，在 60 ms 恢复完全由 PD 控制。每个周期都使用实时反馈，保留原反馈超时与电机输出限幅。

下方的 `check_ankle_handoff.py` 检查三组录包初态和 0、2、4、6、8、10 ms 反馈延迟。每组输出 2 秒的双踝四轴轨迹和一份汇总表。力矩取自并联机构换算及电机量化后的仿真关节输出，不能直接解释为足底支撑力。

本组录包的离线回归判据要求前 20 ms 每 2 ms 力矩变化小于 4 N·m，22 至 160 ms 小于 5 N·m，且初始负载绝对值至少为 10 N·m 的轴在前 20 ms 内不反向或过零。还要检查初始力矩跳变、倾角、位移和触顶记录。以上数值只用于这批录包的回归测试，不会改变真机保护阈值。需同时复核汇总表中的侧倾角度与角速度，避免单纯平滑力矩导致踝关节行程过大。

| 3 次现场初态 × 6 档电机延迟 | 原版 `93ca4e1` | 本版 | 本版含电机速度量化 |
|---|---:|---:|---:|
| 双踝四轴通过 | 12/18 | 18/18 | 18/18 |
| 侧倾前 20 ms 最大单周期力矩变化 | 10.68 N·m | 3.74 N·m | 2.49 N·m |
| 带载侧倾过零或反向 | 7/12 | 0/12 | 0/12 |
| 前 160 ms 踝侧倾角绝对值峰值 | 4.72° | 6.97° | 7.43° |
| 前 2 s 机身倾角峰值 | 4.28° | 4.25° | 4.20° |
| 前 2 s 位移峰值 | 6.22 cm | 6.23 cm | 6.18 cm |

踝侧倾行程增加。两组新仿真均未达到模型的 ±0.2 rad（约 11.46°）边界，160 ms 后侧倾角绝对值不超过 2.27°。将整个接管压缩至 0.05 s 时，18 组均未通过力矩衔接判据，故保留 1 s。未通过该判据不等于摔倒。

**速度反馈的局限。** 由录包瞬间重建姿态时没有真实足底预载。18 组中有 11 组的仿真电机转速曾超过 ±10 rad/s 反馈编码范围。`--encoded-velocity` 按该范围裁剪并做 12 位量化，只作用于仿真反馈。此时 18 组接管和 9 组 62 秒两次起停均通过，不能据此确认真机电机速度或固件量程。另从 fixed 连续站立 5 秒后接管的 44 组均未超出该范围，切换时再施加扰动的 44 组中新旧版本各有 2 组超出。现场仍须核对实际固件量程和速度记录，不要通过增大量程或放宽保护来消除告警。

### 腰部和踝关节延迟反馈复测

手柄版的 PD 反馈按每个关节的时间戳分档。对并联腰部与双踝，反馈年龄舍入到 5 个控制周期时，位置预测时长由 0.5 ms 调为 1.5 ms。踝关节速度估计中，力矩模型的修正系数由 0.65 调为 0.60。其余延迟档位沿用原计算。所有电机仍由 10 ms 原始反馈超时保护覆盖。策略权重、手柄阈值和动作片段保持原样。

下面的 `--combined` 用三次现场记录的初始状态做 24 组闭环仿真。每组叠加 20 ms 策略输入延迟、20 ms 目标延迟、±2° 俯仰偏差、8 或 10 ms 电机反馈延迟，双踝速度分别采用未量化值和 ±10 rad/s 的 12 位编码值。接管后站立 30 s，前推 12 s、回中 6 s，再前推 8 s、回中 6 s。此处从记录重建初态，未重放整段 fixed。原 44 项仍单独验证 fixed 过渡。

复测同时要求两次进入 `walk`，再次起步经过 `restart_transfer`。首个 `ready_stopped` 对应 `stop1_s` 和 `stop2_s`，随后的持续就绪情况看 `ready1_tail_s` 和 `ready2_tail_s`。另记录松杆观察期最后 1 s 内的仿真腰部侧倾角速度绝对值峰值、踝关节逻辑限幅与电机速度超编码范围的次数。脚本退出非零时仍保留结果和失败原因。默认的 `--imu-path original` 沿用原长回放的观测。双踝和腰部在策略观测中取上一控制周期的并联解算值，与直驱轴的理想取样相差一个 2 ms 周期。仿真没有复现物理总线抖动和异步收帧。

`--imu-path filtered` 在 500 Hz 物理步上近似 20 Hz 姿态和角速度低通。`--imu-path paired` 再向手柄策略提供同一输入消息经安装变换后的滤波前样本。两个样本共享偏差、测量噪声和观测延迟。站稳判定和保护始终使用原来的滤波信号。仅推理和航向修正使用有界差值。按同一关节快照中最新的腿部反馈计算增益，6 ms 及以下不修正，至 8 ms 线性增至 1，重力向量差在归一化前限为 0.025，航向差限为 0.025 rad。2 s 滤波接管检查也使用配对路径。

- 接管时，在最新腿部反馈年龄不超过 8 ms 时，角速度差最多补偿 0.12 rad/s。8 至 10 ms 内上限线性增至 0.25 rad/s。前 2 s 结束后用 1 s 淡出角速度差值，静站期间继续读取低通后的角速度。首次接受推杆后用 10 个策略周期恢复角速度修正，行走时修正上限为 0.25 rad/s。
- 仅在首次接管时读取滤波后的初始俯仰角。绝对值不超过 3° 时保持原控制，3° 到 4° 之间逐渐增加预测权重，达到 4° 时使用完整权重。接管后的晃动不会重新触发。前 2 s 用滤波后的俯仰角速度短时预测策略所用的重力方向。反馈年龄从 6 到 8 ms 时，预测权重从 0 线性增至 1，再到 10 ms 时减至 0，此时角速度差修正已达到完整上限。预测时间为 30 ms，角度修正最多 0.015 rad，在 1.4 到 2 s 之间线性退出。该修正只用于手柄策略的初始站立，不改动 IMU 消息、接管判定、关节限位和反馈超时。
- 收步片段结束后，在 `stopped` 和 `ready_stopped` 阶段记录上一个腰部侧倾目标。仅在反馈年龄超过 8 ms 时，沿相邻目标的变化方向做小幅预测。10 ms 时增量为目标差的 20%，增量限于 ±0.012 rad，最终目标仍受原关节限位约束。首次进入和退出该阶段时不增加修正。再次推杆仍需满足原有就绪条件。

可选的 `--noise-seed 22000` 在滤波前添加零均值独立高斯噪声。每轴姿态标准差为 0.001°，角速度三轴分别为 0.012、0.016、0.012 rad/s。各初态种子为指定值加窗口序号。量级参考已有静态记录的高频残差，无法覆盖低频变化、丢包或实际设备差异。

## 增加侧倾补偿前的离线结果

| 检查 | 结果 | 说明 |
|---|---:|---|
| 原始与修正后的 IMU | 各 63/63 符合预期 | 三次切换各取 21 个积分起始偏移。原始窗口全部判冲突，修正后全部一致 |
| fixed 方向检查 | 16/16 | 正常可辨信号通过，单轴反向和时间不足均被拦截 |
| 现场初态接管 2 s | 36/36 | 三个初态、两种滤波、两种速度换算假设、0/4/10 ms 电机延迟。最大倾角 4.52° 以内，最大位移 7.01 cm，起始力矩跳变小于 0.024 N·m |
| 现场初态站 30 s 后两次起停 | 9/9 | 每次 62 s。首次前进 2.17–2.50 m，再次前进 0.72–0.84 m。两次松杆后分别在 2.54 s、2.28 s 进入停稳状态 |
| 原有 MuJoCo 场景 | 158/158 | 固定姿态阻尼 15，切换前扰动 44，切换时扰动 44，松杆 18，长站 33，延长等待 3，持续直行 1 |
| ROS 与原生 C++ | 离线通过 | 两个策略入口的 `--check`、加载校验、合成输入、超时及拒绝逻辑。未打开硬件 |

两轮 44 项中，头两秒最大位移分别为 5.48 cm、9.66 cm。没有并联电机和直驱电机触顶记录，仍有踝关节逻辑限幅，单场景最多 426 个轴采样。现场初态长回放在 10 ms 延迟下三组均有逻辑限幅，最多 157 个轴采样。多轴可在同一时刻计数。持续直行测试两段峰值横移为 0.325 m、0.426 m。原有判据允许这些现象，不能据此宣称没有横漂或力矩裕度充分。

回放按最后一帧可用关节与 IMU 状态初始化，估计足底贴地，假设根部平移初速为零、传感器与骨盆刚性连接。之后由 MuJoCo 闭环计算。模型没有复现吊具、网桥抖动、实际接触和 ROS 调度。关节记录约 100 Hz，控制约 500 Hz。另做的逐帧录包试算在原控制下可逼近前两次目标限位时间，使用同一段失稳后的关节状态时，单改姿态仍可能限位。现在没有证据将全部现象归因于同一处错误。

## 离线复现

直接克隆默认分支，从仓库根目录执行。先按[环境说明](README.md)准备私有仿真模型、Eigen、ONNX Runtime C++ 和仿真 Python，并完成权重校验。以下变量均需使用绝对路径。`WINDOWS` 包含前两次切换的 `switch_01`、`switch_02` 和 `all_events.csv`。`INDEPENDENT` 是另一个包含 `switch_01` 的提取目录。每个窗口需要 `imu.csv`、`joints.csv`、`joy.csv` 和 `events.csv`。原录包、提取窗口与私有模型不随代码发布。无私有窗口时可单独运行标准仿真脚本。历史对照需要本地 Git 包含现场提交 `068d45a`。

```bash
set -eo pipefail
: "${PYTHON:?仿真 Python}" "${ORT_ROOT:?ONNX Runtime C++ 目录}" "${ASSETS:?私有模型目录}" "${WINDOWS:?两次切换提取目录}"
: "${INDEPENDENT:?另一次切换提取目录}"
export PYTHON ORT_ROOT
unset STAND_TRACE_DIR
export LD_LIBRARY_PATH="$ORT_ROOT/lib:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1
unset PYTHONOPTIMIZE
root="$PWD"
sim="$root/offline/stick22000_fixed"
work="$(mktemp -d)"
export HANDOFF_OUTPUT_DIR="$work/results"
echo "$work"
bash "$sim/check_handoff.sh" "$ASSETS"
audit=("$HANDOFF_OUTPUT_DIR"/fixedcheck.*)
test "${#audit[@]}" -eq 1
mkdir "$work/old" "$work/oldbuild"
git archive 068d45adfdcfe6d5b99c1628c2fe0af1429ed4c3 offline/stick22000_fixed src/jljwholebody_deploy src/jljwholebody_hardware | tar -xC "$work/old"
(cd "$work/oldbuild" && bash "$work/old/offline/stick22000_fixed/build.sh")
(
  cd "${audit[0]}"
  "$PYTHON" -B "$sim/check_admission.py"
  for data in "$WINDOWS" "$INDEPENDENT"; do
    "$PYTHON" -B "$sim/check_recording.py" "$data"
    "$PYTHON" -B "$sim/check_recording.py" "$data" --require-consistent
  done
  "$PYTHON" -B "$sim/check_imu_handoff.py" "$WINDOWS" "$INDEPENDENT" "$work/physics3"
  "$PYTHON" -B "$sim/check_ankle_handoff.py" "$WINDOWS" "$INDEPENDENT" "$work/ankles"
  "$PYTHON" -B "$sim/check_incident_walk.py" "$WINDOWS" "$INDEPENDENT" > "$work/walk.csv"
  "$PYTHON" -B "$sim/check_ankle_handoff.py" "$WINDOWS" "$INDEPENDENT" "$work/ankles_encoded" --encoded-velocity
  "$PYTHON" -B "$sim/check_incident_walk.py" "$WINDOWS" "$INDEPENDENT" --encoded-velocity > "$work/walk_encoded.csv"
  "$PYTHON" -B "$sim/replay_observations.py" "$WINDOWS" "$work/recalculated.csv"
  "$PYTHON" -B "$sim/incident_replay.py" "$WINDOWS" "$work/controls" --baseline-mit "$work/oldbuild/mit.so"
  "$PYTHON" -B "$sim/check_incident_walk.py" "$WINDOWS" "$INDEPENDENT" --combined > "$work/combined.csv"
  "$PYTHON" -B "$sim/check_incident_walk.py" "$WINDOWS" "$INDEPENDENT" --combined --imu-path paired > "$work/paired.csv"
  "$PYTHON" -B "$sim/check_incident_walk.py" "$WINDOWS" "$INDEPENDENT" --combined --imu-path paired --noise-seed 22000 > "$work/noisy.csv"
  "$PYTHON" -B "$sim/stand30.py" --imu-path paired > "$work/paired_stand30.csv"
  "$PYTHON" -B "$sim/report_stand30.py" "$work/paired_stand30.csv"
  "$PYTHON" -B "$sim/stand30.py" --imu-path paired --long-pause > "$work/paired_pause.csv"
  "$PYTHON" -B "$sim/report_stand30.py" --long-pause "$work/paired_pause.csv"
)
```

`check_recording.py` 默认执行原始方向冲突的反例检查。加 `--require-consistent` 后使用本版 C++ 姿态转换，要求每个窗口均一致。`incident_replay.py` 另做 96 个诊断对照，包含在仿真中故意注入反向信号的负例，这些试验不计入正常场景的通过数。若安装了 Python ONNX Runtime，可在同一个仿真输出目录运行 `"$PYTHON" -B "$sim/compare_standing_inputs.py" "$WINDOWS" "$INDEPENDENT"`。要独立检查原始比力和陀螺仪，请在已加载 ROS 2 Humble、NumPy 和 SciPy 的系统 Python 环境运行 `/usr/bin/python3 -B offline/stick22000_fixed/audit_imu_bag.py /path/to/closed/bag_0.db3`，只读已停止录制的文件。

## 仍需现场确认

先隔离电机动力并可靠支撑。核对传感器实际固定位置、已知正方向和回中时的姿态、角速度与重力。若安装在可相对骨盆运动的躯干上，需要额外验证躯干到骨盆的换算。另行核对各电机反馈年龄、丢帧和计算延迟。只有这些条件得到独立验证后，才能评估真机接管。不要绕过方向检查或超时保护。

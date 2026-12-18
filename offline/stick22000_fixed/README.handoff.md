# SuperMimic 手柄 22000 步接管验证

从仓库根目录先执行 `bash offline/stick22000_fixed/restore.sh` 合并六份权重并校验四个文件，然后按根 README 构建工作区。仅合并一次，已有不同权重时脚本会退出。
**离线仿真候选，未做真机验证。** 仅手柄配置在非 shadow 驱动时改变 fixed 准备阶段。双踝俯仰目标在 0.2 秒内平滑加入 −0.04 rad 并保持到接管，参数为 danc.stick_stand_pitch_rad。普通部署配置保持原样。默认关闭自动使能并开启 shadow，不能用普通 launch 替代无硬件检查。

## 软件与文件

使用本地部署工作区、ROS 2 Humble、C++17、Eigen、yaml-cpp、ONNX Runtime 1.22、Python 3.12、MuJoCo、NumPy 和 PyYAML。需要构建过原仓库的依赖包。策略文件位于 src/jljwholebody_deploy/config/policies/supermimic/stick_22000，保留 policy.onnx、policy.onnx.data、profile.yaml、goals.f32 四件套。独立配置和 motors_22000.yaml 位于同级 config 根目录。训练 checkpoint 不参与部署。

在仓库根目录运行以下离线检查。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source install/setup.bash
cmake --build build/jljwholebody_deploy -j2
export ROS_LOCALHOST_ONLY=1
build/jljwholebody_deploy/jljwholebody_deploy_node --ros-args \
  -p validate_config_only:=true \
  -p "config_path:=$PWD/src/jljwholebody_deploy/config/deploy.stick_22000.yaml"
```

确认输出包含 stick_22000、2300 frames、shadow=true 和 hardware was not opened。该检查不启动硬件。

## 手柄和补偿

沿用 A + LT 进入 fixed，站姿过渡完成后 RB + X 进入 danc。保持左杆回中，进入策略至少 5 秒并通过连续 25 帧稳定条件，等 ready 后前推至 0.35。低于 0.15 请求收步，等待 ready_stopped 再推。松杆不能代替独立急停。

另外，在手柄策略接管期间向双踝俯仰目标添加短暂偏置。以接管瞬间关节角开始平滑混合。第一秒内按 16u²(1−u)² 缩放，u 为归一化时间。起止偏置和斜率均为零，0.5 秒达到 −0.04 rad。删除 danc.stick_pitch_peak_rad 或设为零可关闭该项。原始 fixed 和普通轨迹模式不使用该项。2 秒和 3 秒仅供离线筛选，部署节点仍限制为 1 秒。髋膝限幅 120 N·m，踝逻辑限幅 40 N·m，腰部反馈补偿 Kd 5。未放宽电机协议和故障保护。

## 重跑验收

在仓库根目录用匹配的 Python 和运行库执行。脚本新建独立目录，任一必要组未通过时返回非零。

```bash
export PYTHON="$HOME/miniconda3/envs/supermimic312/bin/python"
export ORT_ROOT="$HOME/jljwholebody-supermimic/third_party/onnxruntime-linux-x64-1.22.0"
bash offline/stick22000_fixed/check_handoff.sh "$HOME/jlj_handle _lever/stick22000/closed_loop"
```


复测需要实验室 closed_loop 目录中的 model.mjb、init.npz、protocol.csv 和 config，文件指纹见 assets.sha256。模型与初始状态用于仿真，部署不读取这些文件。结果在脚本打印的新目录。也可以在本目录运行 python3 report_handoff.py 复核已提交的 CSV。

## 离线结果

|场景|通过|准备期腰电机峰值 N·m|接管后腰电机峰值 N·m|前两秒最大位移 cm|最大倾斜 °（前两秒）|
|---|---:|---:|---:|---:|---:|
|fixed 初态扰动后先站 5 秒再接管|44/44|25.13|20.76|6.72|6.30|
|settled 从 −1° 站 5 秒再施加接管扰动|44/44|6.65|26.10|13.16|10.42|

每项保留站立末态，运行 37 秒，检查两次起停、前进距离、停稳速度、最终 ready_stopped 和电机饱和。腰部并联电机仍按 30 N·m 检查。两轮均无腰部电机饱和。踝关节空间 ±40 N·m 限幅仍会生效，单项最多 1849 个轴采样，不能解释为电机超限。并联位置反馈最大误差约 0.071 rad，目标裁剪见 audit_target_clamps。1100 个松杆时刻的状态机测试中，等待进入制动最长 3.74 秒，423 帧后最长 0.60 秒，另需实际收步时间。

MuJoCo 调用了 C++ 策略、反馈和并联解算，未覆盖完整 ROS 时序、真实负载与足底接触。禁止无人保护直接行走。先核对双踝符号、零位、IMU、反馈延迟与急停，在防跌保护下先记录 fixed 和接管前后两秒，确认无异常后才考虑短距离试走。异常时中止，保留日志并回退原配置。不要以提高电机限值掩盖异常。

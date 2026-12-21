"""One attended session, one immutable policy choice. Use one_policy.sh."""
import argparse
import fcntl
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "src/jljwholebody_deploy/config"
STICK = CONFIG / "deploy.stick_22000.yaml"
PROFILES = {"loco": (CONFIG / "deploy.yaml", "A + RB", "LIVE-LOCO"),
            "stick22000": (STICK, "RB + X", "LIVE-22000")}


def require(ok, reason):
    if not ok:
        raise SystemExit("STOP  " + reason)


def preflight(policy, cfg):
    require(Path.cwd() == ROOT and os.environ.get("ROS_LOCALHOST_ONLY") == "1",
            "请从 tools/one_policy.sh 进入本工作区")
    for pkg in ("jljwholebody_deploy", "jljwholebody_hardware", "jljwholebody_joystick", "dm_imu"):
        prefix = subprocess.check_output(["ros2", "pkg", "prefix", pkg], text=True).strip()
        require(Path(prefix) == ROOT / "install" / pkg, "工作区不匹配 " + pkg)
    conf = yaml.safe_load(cfg.read_text())["deployment"]
    sw = conf["joystick"]["mode_switch"]
    require([sw[k] for k in ("a_button_index", "danc_button_index", "lb_button_index",
                             "rb_button_index", "lt_axis_index", "lt_pressed_threshold")]
            == [0, 2, 4, 5, 4, 0.5], "手柄按键定义与单策略入口不一致")
    require(all(conf["topics"][k] == v for k, v in
                {"joy": "/joy", "mode": "/deploy/mode", "status": "/deploy/status",
                 "imu": "/imu/data"}.items()), "话题映射不匹配")
    require(conf["modes"]["startup_mode"] == "passive" and conf["loop"]["disable_on_exit"]
            and conf["modes"]["fixed"]["transition_duration_s"] == 5.0, "启动配置不匹配")
    if policy == "stick22000":
        subprocess.run(["bash", "tools/check_stick.sh"], check=True)
        subprocess.run(["bash", "tools/stick_22000.sh", "--launch-check"], check=True)
    else:
        require(conf["policy"]["shadow_mode"] is False and conf["loop"]["enable_on_start"]
                and conf["motor_config_path"] == ""
                and conf["policy"]["profile_path"] == "policies/active.yaml", "loco 配置不匹配")
        node = ROOT / "install/jljwholebody_deploy/lib/jljwholebody_deploy/jljwholebody_deploy_node"
        result = subprocess.run([str(node), "--ros-args", "-p", "validate_config_only:=true",
                                 "-p", "stick_22000_live:=false", "-p", "config_path:=" + str(cfg)],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        print(result.stdout)
        require(result.returncode == 0 and "hardware was not opened" in result.stdout
                and "input=490 output=29" in result.stdout, "原行走模型离线检查失败")


def no_other_controller():
    blocked = {"jljwholebody_deploy_node", "ros2_control_node", "controller_manager",
               "joystick_node", "dm_imu_node", "one_policy_pad.py"}
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            cmd = path.read_bytes().split(b"\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        for arg in cmd[:4]:
            if os.fsdecode(arg).rsplit("/", 1)[-1] in blocked:
                raise SystemExit(f"STOP  检测到已有控制或输入进程 PID {path.parent.name}")


def run_session(policy, cfg, joy, imu_port, topic):
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, RegisterEventHandler, Shutdown
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node

    pad = ExecuteProcess(cmd=[sys.executable, "-B", "-u", str(ROOT / "tools/one_policy_pad.py"),
                              policy, joy, topic], output="screen")
    imu = Node(package="dm_imu", executable="dm_imu_node", name="dm_imu_node", output="screen",
               parameters=[{"port": imu_port, "baud": 921600, "frame_id": "imu_link",
                            "publish_pose": False}])

    def controller(config, *, inputs_only):
        return Node(package="jljwholebody_deploy", executable="jljwholebody_deploy_node",
                    name="jljwholebody_deploy", output="screen", remappings=[("/joy", topic)],
                    parameters=[{"config_path": str(config), "validate_config_only": False,
                                 "stick_inputs_only": inputs_only,
                                 "stick_22000_live": not inputs_only and policy == "stick22000"}])

    # Both sessions use the existing neutral-pad + upright-IMU check before CAN.
    # This short-lived probe exits without creating a motor manager. The actual
    # 22000 controller also keeps its own in-driver pre-arm checks.
    probe = controller(STICK, inputs_only=True)
    failed = False

    def exited(event, context):
        nonlocal failed
        if context.is_shutdown:
            return []
        if not failed and event.action is probe and event.returncode == 0:
            print(f"输入检查完成。本轮唯一策略 {policy}，即将由原部署节点启动。", flush=True)
            return [controller(cfg, inputs_only=False)]
        failed = True
        return [Shutdown(reason=f"{event.process_name} exited ({event.returncode})")]

    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=exited)), pad, imu, probe]))
    return service.run() or int(failed)


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="只验证配置，不打开设备")
    mode.add_argument("--live", action="store_true", help="现场确认后尝试使能电机")
    parser.add_argument("policy", choices=PROFILES)
    parser.add_argument("paths", nargs="*", metavar="PATH")
    args = parser.parse_args()
    cfg, chord, confirm = PROFILES[args.policy]
    print(f"本轮 {args.policy}  按键 {chord}  配置 {cfg.name}", flush=True)
    if args.check:
        require(not args.paths, "--check 不接受设备路径")
        preflight(args.policy, cfg)
        return 0

    require(sys.stdin.isatty() and len(args.paths) == 3, '需要现场终端及 "$JOY" "$IMU" "$R"')
    joy, imu, raw = args.paths
    trial = Path(raw).resolve(strict=True)
    require(trial.parent == (Path.home() / "jlj-tests").resolve() and (trial / "session.bash").is_file()
            and trial == Path(os.environ.get("R", "/")).resolve() and not (trial / "bag").exists()
            and not (trial / "selected_joy_topic").exists(), "请用 new_trial.sh 新建独立记录目录")
    require(joy.startswith("/dev/input/") and imu.startswith("/dev/") and
            Path(joy).is_char_device() and Path(imu).is_char_device() and not Path(joy).samefile(imu)
            and os.access(joy, os.R_OK) and os.access(imu, os.R_OK | os.W_OK), "检查手柄和 IMU 路径及权限")
    lock = (trial.parent / ".one_policy.lock").open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("STOP  已有单策略会话")
    no_other_controller()
    preflight(args.policy, cfg)
    topic = f"/jlj_one_{args.policy}_{secrets.token_hex(8)}/joy"
    motors = (CONFIG / "motors_22000.yaml" if args.policy == "stick22000" else
              ROOT / "install/jljwholebody_hardware/share/jljwholebody_hardware/config/dm_motor_whole_body.yaml")
    shutil.copyfile(cfg, trial / "selected_deploy.yaml")
    shutil.copyfile(motors, trial / "selected_motors.yaml")
    with (trial / "selected_joy_topic").open("x") as f:
        f.write(topic + "\n")
    print(f"仅允许 {args.policy} ({chord})，控制输入 {topic}。请先启动录包和状态监视。")
    print("启动会使能电机。确认防跌、硬急停、标定、所有轴反馈、MIT 量程和网桥正常。")
    print("肩关节锁死、反馈中断、姿态异常或存在其他控制器时请立即取消。")
    require(input(f"现场确认请输入 {confirm} 并回车 > ") == confirm, "未确认，已取消")
    no_other_controller()
    for i in range(4):
        link = subprocess.check_output(["ip", "-o", "link", "show", f"vcan{i}"], text=True)
        require("UP" in link.partition("<")[2].partition(">")[0].split(",") and "mtu 72 " in link,
                f"检查 vcan{i} 状态和 MTU")
    return run_session(args.policy, cfg, joy, imu, topic)


if __name__ == "__main__":
    sys.exit(main())

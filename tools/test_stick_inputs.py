"""Synthetic ROS messages on private, random topics. Never use a live flag or device."""
import pathlib, subprocess, sys, time, uuid
import rclpy
from sensor_msgs.msg import Joy, Imu

node, config, out=sys.argv[1:]
prefix='/test_stick_'+uuid.uuid4().hex
rclpy.init()
src=rclpy.create_node('stick_test_'+uuid.uuid4().hex)
pad=src.create_publisher(Joy, prefix+'/joy',10)
imu=src.create_publisher(Imu, prefix+'/imu',10)

def check(positive):
    log=pathlib.Path(out)/('inputs_ok.log' if positive else 'inputs_rejected.log')
    with log.open('w') as output:
        proc=subprocess.Popen([node,'--ros-args','-p','config_path:='+config,
            '-p','stick_inputs_only:=true','-p','stick_22000_live:=false',
            '-r','/joy:='+prefix+'/joy','-r','/imu/data:='+prefix+'/imu'],
            stdout=output,stderr=subprocess.STDOUT)
        try:
            start=time.monotonic()
            connected=None
            while proc.poll() is None and time.monotonic()-start<22:
                if pad.get_subscription_count() and imu.get_subscription_count() and connected is None:
                    connected=time.monotonic()
                t=time.monotonic()-(connected or start)
                joy=Joy(axes=[0.]*8,buttons=[0]*16)
                sample=Imu()
                sample.orientation.w=1.
                stamp=src.get_clock().now().to_msg()
                joy.header.stamp=stamp
                # Separate objects so injecting a stale IMU stamp cannot age the joystick.
                sample.header.stamp=src.get_clock().now().to_msg()
                if not positive:
                    # Discovery runs inside the node's 15-second preflight.
                    # Each error must span two 500 ms diagnostics even when
                    # discovery takes a few seconds. Start the last at 8.75 s.
                    case = int(t / 1.25)
                    if case == 0: joy.axes[1]=-1.
                    elif case == 1: sample.orientation.w=0.
                    elif case == 2: sample.angular_velocity.x=float('nan')
                    elif case == 3: sample.orientation.x=1.
                    elif case == 4: joy.axes=[]
                    elif case == 5: joy.buttons[2]=1
                    elif case == 6: joy.header.stamp.sec-=2
                    else: sample.header.stamp.sec-=2
                pad.publish(joy)
                imu.publish(sample)
                time.sleep(.01)
            if proc.poll() is None: raise RuntimeError('timeout: '+str(log))
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
    text=log.read_text()
    expected='PASS neutral gamepad and upright IMU' if positive else 'motor startup blocked'
    if connected is None or proc.returncode!=int(not positive) or expected not in text:
        sys.exit('ROS prearm failed: '+text[-750:])
    if not positive:
        for reason in ('joy_axis[1]', 'imu_norm2=', 'gyro_nonfinite', 'tilt_deg=',
                       'joy_shape', 'joy_button[2]', 'joy_source_age_ms=', 'imu_source_age_ms=',
                       'STICK_ABORT stage=wait', 'check_ros_ns='):
            if reason not in text:
                sys.exit(f'Missing startup reason {reason} in {log}')
    print('PASS ROS synthetic '+('stable neutral inputs' if positive else 'held / bad IMU / tilt / malformed / stale inputs blocked'))

try:
    check(True)
    check(False)
finally:
    src.destroy_node()
    rclpy.shutdown()

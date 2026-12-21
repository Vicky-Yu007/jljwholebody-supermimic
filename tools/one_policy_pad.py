"""Adapt the original Flydigi publisher. No ROS relay timer or controller here."""
import argparse
import re
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from jljwholebody_joystick.joystick_node import JljWholebodyJoystickNode


class SelectedPublisher:
    """Filter complete, freshly stamped messages before their only publication."""

    def __init__(self, node, policy):
        self.node = node
        self.output = node.publisher
        self.policy = policy
        self.blocked = True
        self.fixed_since = None
        self.status_time = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode_sub = node.create_subscription(String, "/deploy/mode", self.on_mode, qos)
        self.status_sub = node.create_subscription(String, "/deploy/status", self.on_status, 1)

    def on_mode(self, msg):
        self.fixed_since = monotonic() if msg.data == "fixed" else None
        self.status_time = None
        self.blocked = True

    def on_status(self, msg):
        fields = msg.data.split()
        good = ("mode=fixed" in fields and "faults=0" in fields and "stale" not in fields)
        self.status_time = monotonic() if good else None

    def ready(self, msg):
        now = monotonic()
        return (self.fixed_since is not None and now - self.fixed_since >= 5.0
                and self.status_time is not None and now - self.status_time < 2.0
                and self.node.count_publishers(self.mode_sub.topic_name) == 1
                and self.node.count_publishers(self.status_sub.topic_name) == 1
                and self.node.count_publishers(self.output.topic_name) == 1
                and all(abs(v) < 0.15 for v in msg.axes[:4]))

    def publish(self, msg):
        # The stock driver already copied axes/buttons under its device lock.
        # Never edit the evdev state, insert a press or refresh a timestamp.
        b = msg.buttons
        a, x, lb, rb = b[0], b[2], b[4], b[5]
        lt = msg.axes[4] >= 0.05
        if not (a or x or lb or rb or lt):
            self.blocked = False
        if lb or lt or (a and x):
            self.blocked = True
        if rb and (a or x):
            selected = (a and not x) if self.policy == "loco" else (x and not a)
            if self.blocked or not selected or not self.ready(msg):
                if not self.blocked:
                    reason = "本轮未选择该策略" if not selected else "需 fixed 满 5 秒、状态正常且摇杆回中"
                    self.node.get_logger().warning(reason + "，请完全松开组合键")
                self.blocked = True
                b[5] = 0  # A or X remains asserted, so the pad cannot look neutral.
        # A+LB, A+LT, directions, analog axes and all watchdog timing stay native.
        self.output.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("policy", choices=("loco", "stick22000"))
    parser.add_argument("device")
    parser.add_argument("topic")
    args = parser.parse_args()
    if not re.fullmatch(r"/jlj_one_" + args.policy + r"_[0-9a-f]{16}/joy", args.topic):
        parser.error("Expected the dedicated session topic")
    rclpy.init(args=["one_policy_pad", "--ros-args", "-p", "device_path:=" + args.device,
                     "-p", "joy_topic:=" + args.topic])
    node = JljWholebodyJoystickNode()
    try:
        if node.publisher.topic_name != args.topic or node.device_path != args.device:
            raise RuntimeError("Incorrect gamepad device or topic")
        node.publisher = SelectedPublisher(node, args.policy)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.device is not None:
            node.device.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

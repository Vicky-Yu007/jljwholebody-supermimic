"""Test the ROS joystick driver using a virtual device, without a robot."""
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
from threading import Lock
from sensor_msgs.msg import Joy
from evdev import ecodes as ev
import jljwholebody_joystick.joystick_node as j

node = Obj(device=None, lock=Lock(), msg=Joy(), frame_id='test', publisher=Mock(),
           get_clock=Mock(), get_logger=Mock(), axis_map={ev.ABS_Y:1}, button_map={ev.BTN_X:2},
           axis_min={}, axis_max={}, axis_center={}, deadzone=.10)
from builtin_interfaces.msg import Time
node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
for key in ['publish_joy','ensure_connected','init_axis','normalize','read_events']:
    setattr(node,key,getattr(j.JljWholebodyJoystickNode,key).__get__(node))
node.publish_joy()
node.publisher.publish.assert_not_called()
dev = Mock()
dev.capabilities.return_value = {ev.EV_ABS:[(ev.ABS_Y,Obj(min=-100,max=100))]}
dev.absinfo.return_value.value = -100
dev.active_keys.return_value = [ev.BTN_X]
node.find_device = lambda: dev
with patch.object(j,'Thread'):
    node.ensure_connected()
node.publish_joy()
node.publisher.publish.assert_not_called()
node.msg.axes[1] = 0.
node.publish_joy()
node.publisher.publish.assert_not_called()
node.msg.buttons[2] = 0
node.publish_joy()
assert node.publisher.publish.call_count == 1
node.msg.axes[1] = -1.
node.publish_joy()
assert node.publisher.publish.call_args.args[0].axes[1] == -1.
dev.read_loop.side_effect = OSError('unplug')
node.read_events()
node.publish_joy()
assert node.device is None and not any(node.msg.axes) and node.publisher.publish.call_count==2
with patch.object(j,'Thread'):
    node.ensure_connected()
node.publish_joy()
assert node.publisher.publish.call_count==2
dev.read_loop.side_effect = None
dev.read_loop.return_value = [Obj(type=ev.EV_SYN,code=ev.SYN_DROPPED)]
node.read_events()
assert node.device is None
print('PASS disconnected / held input / neutral / forward / unplug / reconnect / overflow')

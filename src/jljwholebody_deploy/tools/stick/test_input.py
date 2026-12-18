"""Exercise the gamepad driver without opening a device or starting ROS."""
from threading import Lock
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from evdev import ecodes as ev
from sensor_msgs.msg import Joy
import jljwholebody_joystick.joystick_node as j

driver = j.JljWholebodyJoystickNode
node = Obj(
    device=None, lock=Lock(), msg=Joy(), frame_id='test', publisher=Mock(),
    get_clock=Mock(), get_logger=Mock(), device_path='', device_name_contains='',
    axis_map={ev.ABS_X: 0, ev.ABS_Y: 1, ev.ABS_Z: 4},
    button_map={ev.BTN_A: 0, ev.BTN_X: 2, ev.BTN_TL: 4, ev.BTN_TR: 5},
    axis_min={}, axis_max={}, axis_center={}, deadzone=.10, reconnect_after=0.,
    flatten_codes=driver.flatten_codes,
)
node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
for key in ('publish_joy', 'ensure_connected', 'init_axis', 'normalize', 'read_events',
            'find_device', 'is_supported_device'):
    setattr(node, key, getattr(driver, key).__get__(node))


def virtual(name='gamepad'):
    dev = Mock()
    dev.name = dev.path = name
    dev.capabilities.return_value = {
        ev.EV_ABS: [(code, Obj(min=0 if code == ev.ABS_Z else -100, max=100))
                    for code in node.axis_map],
        ev.EV_KEY: list(node.button_map),
    }
    dev.absinfo.side_effect = lambda code: Obj(value=0)
    dev.active_keys.return_value = []
    return dev


node.publish_joy()
node.publisher.publish.assert_not_called()
pad = virtual()
touch = virtual('touchscreen')
touch.capabilities.return_value.pop(ev.EV_KEY)
broken = virtual('broken')
broken.capabilities.side_effect = OSError('vanished')
with patch.object(j, 'list_devices', return_value=['1', '2', '3']), \
        patch.object(j, 'InputDevice', side_effect=[touch, broken, pad]):
    assert node.find_device() is pad
    touch.close.assert_called_once()
    broken.close.assert_called_once()
assert node.is_supported_device(pad)
for key in node.button_map:
    missing = virtual()
    missing.capabilities.return_value[ev.EV_KEY].remove(key)
    assert not node.is_supported_device(missing)
for axis in node.axis_map:
    missing = virtual()
    missing.capabilities.return_value[ev.EV_ABS] = [
        code for code in node.axis_map if code != axis]
    assert not node.is_supported_device(missing)
with patch.object(j, 'list_devices', return_value=['1', '2']), \
        patch.object(j, 'InputDevice', side_effect=[pad, virtual()]):
    assert node.find_device() is None
    pad.close.assert_called_once()
node.device_path = '/dev/input/by-id/test'
node.device_name_contains = 'GAMEPAD'
with patch.object(j, 'InputDevice', return_value=pad) as open_device:
    assert node.find_device() is pad
    open_device.assert_called_once_with(node.device_path)
assert not node.is_supported_device(virtual('other controller'))
bad = virtual()
bad.capabilities.return_value[ev.EV_ABS][1][1].max = -100
with patch.object(j, 'InputDevice', return_value=bad):
    node.ensure_connected()
    assert node.device is None
    bad.close.assert_called_once()

dev = virtual()
dev.absinfo.side_effect = lambda code: Obj(value=-100 if code == ev.ABS_Y else 0)
dev.active_keys.return_value = [ev.BTN_X]
with patch.object(j, 'Thread'), patch.object(j, 'InputDevice', return_value=dev):
    node.ensure_connected()
assert node.normalize(ev.ABS_Y, -150) == -1.
assert node.normalize(ev.ABS_Y, 5) == 0.
assert node.normalize(ev.ABS_Z, 50) == .5
node.publish_joy()
node.publisher.publish.assert_not_called()
node.msg.axes[1] = 0.
node.publish_joy()
node.publisher.publish.assert_not_called()
node.msg.buttons[2] = 0
node.publish_joy()
assert node.publisher.publish.call_count == 1


def events():
    yield Obj(type=ev.EV_ABS, code=ev.ABS_Y, value=-100)
    yield Obj(type=ev.EV_KEY, code=ev.BTN_TR, value=1)
    node.publish_joy()
    packet = node.publisher.publish.call_args.args[0]
    assert packet.axes[1] == 0. and not packet.buttons[5]
    yield Obj(type=ev.EV_KEY, code=ev.BTN_X, value=1)
    yield Obj(type=ev.EV_SYN, code=ev.SYN_REPORT)
    node.publish_joy()
    packet = node.publisher.publish.call_args.args[0]
    assert packet.axes[1] == -1. and packet.buttons[5] and packet.buttons[2]
    raise OSError('unplug')


dev.read_loop.return_value = events()
with patch.object(j, 'monotonic', return_value=1):
    node.read_events()
    node.publish_joy()
    assert node.device is None and node.wait_for_neutral
    assert not any(node.msg.axes) and not any(node.msg.buttons)
    assert node.publisher.publish.call_count == 3
    with patch.object(j, 'InputDevice') as open_device:
        node.ensure_connected()
        open_device.assert_not_called()
with patch.object(j, 'monotonic', return_value=2), patch.object(j, 'Thread'), \
        patch.object(j, 'InputDevice', return_value=dev):
    node.ensure_connected()
node.publish_joy()
assert node.device is dev and node.publisher.publish.call_count == 3
dev.read_loop.return_value = [Obj(type=ev.EV_SYN, code=ev.SYN_DROPPED)]
node.read_events()
node.publish_joy()
assert node.device is None and node.publisher.publish.call_count == 3
print('PASS device filtering / ambiguity / invalid axes / neutral / coherent packets / '
      'forward / unplug / reconnect / overflow')

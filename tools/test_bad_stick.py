"""Failure paths are exercised only under validate_config_only."""
import pathlib
import subprocess
import sys
import yaml
node, source, out = map(pathlib.Path, sys.argv[1:])
for name, expected in [
        ('imu_convention', 'Invalid 22000 IMU convention'),
        ('imu_missing', 'Invalid 22000 IMU convention'),
        ('missing', 'Invalid 22000 configuration'), ('pulse', 'Invalid 22000 configuration'),
        ('duplicate', 'Duplicate motor name'), ('wrong_range', 'Unexpected parallel MIT'),
        ('wrong_button', 'Invalid stick gamepad layout'), ('reversed_axis', 'Invalid stick gamepad layout'), ('disabled_trim', 'Invalid 22000 configuration'), ('duration', 'requires one second takeover')]:
    data = yaml.safe_load(source.read_text())
    d = data['deployment']
    for section, key in [(d,'motor_config_path'),(d['danc'],'bundle_path'),(d['policy'],'profile_path')]:
        section[key] = str(source.parent/section[key])
    if name == 'imu_convention':
        d['imu_mount']['orientation_convention'] = 'ros'
    elif name == 'imu_missing':
        del d['imu_mount']['orientation_convention']
    elif name == 'missing':
        d['danc']['bundle_path'] = str(out/'absent')
    elif name == 'pulse':
        d['danc']['stick_pitch_peak_rad'] = .04
    elif name == 'wrong_button':
        d['joystick']['mode_switch']['danc_button_index'] = 3
    elif name == 'reversed_axis':
        d['joystick']['command']['lin_x_sign'] = 1.
    elif name == 'disabled_trim':
        d['danc']['stick_stand_pitch_rad'] = d['danc']['stick_pitch_peak_rad'] = 0.
    elif name == 'duration':
        d['danc']['takeover_duration_s'] = .05
    else:
        m = yaml.safe_load(pathlib.Path(d['motor_config_path']).read_text())
        if name == 'duplicate':
            m['motors'][0]['name'] = m['motors'][1]['name']
        else:
            next(x for x in m['motors'] if x['name']=='right_ankle_parallel_1')['limits']['torque_max'] = 28
        path = out/(name+'_motors.yaml')
        path.write_text(yaml.safe_dump(m))
        d['motor_config_path'] = str(path)
    path = out/(name+'.yaml')
    path.write_text(yaml.safe_dump(data))
    res = subprocess.run([node,'--ros-args','-p','validate_config_only:=true','-p','config_path:='+str(path)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30)
    (out/(name+'.log')).write_text(res.stdout)
    if res.returncode != 1 or expected not in res.stdout:
        sys.exit(f'Unexpected {name} result {res.returncode}: {res.stdout[-600:]}')
    print('PASS rejected', name)

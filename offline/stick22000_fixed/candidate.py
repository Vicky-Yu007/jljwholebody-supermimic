import mujoco as mj, numpy as np, ctypes as ct, json, multiprocessing as mp, sys, csv
from pathlib import Path
import math
from stress_cases import Perturb,SCENARIOS
"""Closed-loop MuJoCo test. No ROS hardware or CAN devices are opened."""
import ctypes as ct
import csv
import json
import sys
from pathlib import Path

class Native:
    def __init__(self, work, count):
        self.bundle = work/'export/bundle'
        self.lib = lib = ct.CDLL(str(work/'policy.so'))
        vec = np.ctypeslib.ndpointer(np.float64, ndim=1, flags='C_CONTIGUOUS')
        lib.stick_open.argtypes = [ct.c_char_p]
        lib.stick_open.restype = ct.c_void_p
        lib.stick_step_heading.argtypes = [ct.c_void_p, vec, ct.c_float, vec, ct.c_double, ct.c_double]
        lib.stick_step_heading.restype = ct.c_char_p
        if hasattr(lib, 'stick_step_imu'):
            lib.stick_step_imu.argtypes = lib.stick_step_heading.argtypes + [vec]
            lib.stick_step_imu.restype = ct.c_char_p
        self.feedback_ms = 0.
        lib.stick_close.argtypes = [ct.c_void_p]
        lib.stick_close.restype = None
        self.count = count
        self.handles = []

    def close(self):
        for h in self.handles:
            self.lib.stick_close(h)
        self.handles.clear()

    def reset(self):
        self.close()
        for _ in range(self.count):
            h = self.lib.stick_open(bytes(self.bundle))
            if not h:
                raise RuntimeError('C++ bundle load failed')
            self.handles.append(h)

    def infer(self, state, axis):
        out = np.empty((self.count,30))
        phases = []
        for i,h in enumerate(self.handles):
            if len(state[i]) == 72:
                p = self.lib.stick_step_imu(h,state[i],float(axis),out[i],self.feedback_ms,state[i,64],state[i,65:])
            else:
                p = self.lib.stick_step_heading(h,state[i],float(axis),out[i],self.feedback_ms,state[i,64])
            if not p:
                raise RuntimeError('C++ step failed')
            phases.append(p.decode())
        if not np.isfinite(out).all():
            raise ValueError('non-finite target')
        return out[:,:29], phases, out[:,29].astype(int)


def pitched_root_pose(model, qpos, pitch_degrees, roll_degrees=0):
    feet = [i for i in range(model.ngeom)
            if "_foot" in model.geom(i).name and model.geom(i).name.endswith("_collision")]
    if not feet or not np.all(model.geom_type[feet] == mj.mjtGeom.mjGEOM_CAPSULE):
        raise ValueError("Expected capsule foot collision geoms")
    data = mj.MjData(model)
    data.qpos[:] = qpos
    mj.mj_fwdPosition(model, data)
    radius, half_length = model.geom_size[feet, :2].T
    lowest = np.min(data.geom_xpos[feet, 2] - radius
                    - half_length * np.abs(data.geom_xmat[feet, 8]))
    half_pitch = math.radians(pitch_degrees) / 2
    pitch = np.array([math.cos(half_pitch), 0., math.sin(half_pitch), 0.])
    half_roll = math.radians(roll_degrees) / 2
    roll = np.array([math.cos(half_roll), math.sin(half_roll), 0., 0.])
    offset = np.empty(4)
    mj.mju_mulQuat(offset, pitch, roll)
    mj.mju_mulQuat(data.qpos[3:7], offset, qpos[3:7])
    mj.mj_fwdPosition(model, data)
    pitched_lowest = np.min(data.geom_xpos[feet, 2] - radius
                            - half_length * np.abs(data.geom_xmat[feet, 8]))
    data.qpos[2] += lowest - pitched_lowest
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, data.qpos[3:7])
    return data.qpos[:7].copy(), -rotation[6:9].astype(np.float32)

CASES = [("fixed", 0, 0, 0, 0)]
for angle in (-4, -2, 2, 4):
    CASES.extend([(f"pitch{angle:+}", angle, 0, 0, 0),
                  (f"roll{angle:+}", 0, angle, 0, 0)])
for pitch in (-2, 2):
    for roll in (-2, 2):
        CASES.append((f"combined{pitch:+}/{roll:+}", pitch, roll, 0, 0))
for sign in (-1, 1):
    CASES.append((f"pitch_rate{sign:+}", 0, 0, sign * .1, 0))
    CASES.append((f"walk_lateral{sign:+}", 0, 0, 0, sign * .1))



m=mj.MjModel.from_binary_path('model.mjb')
q=np.load('init.npz')['q']
joints=json.load(open('export/bundle/profile.yaml'))['joints']
for i,j in enumerate(joints):assert m.joint(i+1).name=='robot/'+j['name']+'_joint'
kp,kd,cap,lo,hi=[np.array([j[k] for j in joints]) for k in ('kp','kd','effort_limit','lower','upper')]
ids=m.actuator_trnid[:,0]-1
assert np.allclose(cap[ids],m.actuator_forcerange[:,1])
m.opt.timestep=.002
m.actuator_gainprm[:,0]=1
m.actuator_biasprm[:]=0

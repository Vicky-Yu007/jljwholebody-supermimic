"""Closed-loop MuJoCo test. No ROS hardware or CAN devices are opened."""
import ctypes as ct
import csv
import json
import sys
from pathlib import Path

import numpy as np
import torch
from supermimic.envs import make_env, SuperMimicEnvCfgArgs
from a00_takeover_pitch_audit import pitched_root_pose
from a00_joystick_robust import CASES


class Native:
    def __init__(self, work, count):
        self.bundle = work/'export/bundle'
        self.lib = lib = ct.CDLL(str(work/'policy.so'))
        vec = np.ctypeslib.ndpointer(np.float64, ndim=1, flags='C_CONTIGUOUS')
        lib.stick_open.argtypes = [ct.c_char_p]
        lib.stick_open.restype = ct.c_void_p
        lib.stick_step.argtypes = [ct.c_void_p, vec, ct.c_float, vec]
        lib.stick_step.restype = ct.c_char_p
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
            p = self.lib.stick_step(h,state[i],float(axis),out[i])
            if not p:
                raise RuntimeError('C++ step failed')
            phases.append(p.decode())
        if not np.isfinite(out).all():
            raise ValueError('non-finite target')
        return out[:,:29], phases, out[:,29].astype(int)


@torch.no_grad()
def main(work, port, case):
    stress = len(sys.argv)>4 and sys.argv[4]=='stress'
    perturb = None
    if stress:
        from stress import CASES as trials, Perturb
        perturb = Perturb()
    else:
        trials = CASES
    cases = [c for c in CASES if c[0]==case] if port else trials
    if not cases:
        raise ValueError([c[0] for c in CASES])
    n = len(cases)
    engine = Native(work,n)
    env = make_env(SuperMimicEnvCfgArgs(npz_files=[str(work/'refs/walk.npz')],
        num_envs=n, sampling_mode='start', reset_noise=False, obs_noise=False,
        action_noise_std=0., domain_randomization=False, record_transitions=False,
        episode_length_s=3600, debug_vis=False), device='cuda:0')
    robot = env.scene['robot']
    sim = env.sim
    model = sim.mj_model
    ids = [int(i) for i in model.actuator_trnid[:,0] if 'ankle' in model.joint(int(i)).name]
    assert len(ids)==4
    idx = [i for i,j in enumerate(model.actuator_trnid[:,0]) if j in ids]
    assert np.allclose(model.actuator_forcerange[idx],[-40,40]) and model.actuator_forcelimited[idx].all()
    dofs = model.jnt_dofadr[ids].tolist()
    cmd = env.command_manager.get_term('motion')
    cmd.forced_frame[:] = 0
    cmd.cfg.resampling_time_range = (1e9,1e9)
    update = cmd._update_command
    def pin(env_ids=None):
        cmd.frame.zero_()
        update(env_ids)
    cmd._update_command = pin
    tick = 0
    initial = gravity = None
    requested = False
    status = None
    def initialize():
        nonlocal initial, gravity, tick, requested
        engine.reset()
        tick, requested = 0, False
        poses, g = zip(*(pitched_root_pose(model,q,c[1],c[2])
                         for q,c in zip(sim.data.qpos.cpu().numpy(),cases,strict=True)))
        gravity = np.stack(g)
        robot.write_root_link_pose_to_sim(torch.tensor(np.stack(poses),device=env.device,dtype=torch.float32))
        v = torch.zeros((n,6),device=env.device)
        v[:,4] = v.new_tensor([c[3] for c in cases])
        robot.write_root_link_velocity_to_sim(v)
        sim.forward()
        initial = robot.data.joint_pos.clone()
    def action(_):
        nonlocal tick
        if not port and not stress and tick==550:
            v = torch.cat([robot.data.root_link_lin_vel_w,robot.data.root_link_ang_vel_w],1)
            v[:,1] += v.new_tensor([c[4] for c in cases])
            ii = torch.tensor([i for i,c in enumerate(cases) if c[4]],device=env.device)
            robot.write_root_link_velocity_to_sim(v[ii],env_ids=ii)
            sim.forward()
        state = torch.cat([robot.data.joint_pos,robot.data.joint_vel,robot.data.root_link_ang_vel_b,
                           robot.data.projected_gravity_b],1).cpu().numpy().astype(np.float64)
        if tick==0:
            state[:,61:] = gravity
        if not np.isfinite(state).all():
            raise RuntimeError('Invalid simulated sensor data')
        if perturb:
            state = perturb.sense(state)
        y, phases, frames = engine.infer(state,requested)
        action.phases = phases
        if status is not None and tick%5==0:
            status.content = f'**{tick/50:.1f}s · {phases[0]} · frame {frames[0]} · 推杆 {int(requested)}**'
        u = min(tick/50,1.)
        target = torch.lerp(initial,initial.new_tensor(y),u*u*(3-2*u))
        if perturb:
            target = initial.new_tensor(perturb.actuate(target.cpu().numpy()))
        tick += 1
        return (target-robot.data.default_joint_pos)/.18

    try:
        if port:
            import viser
            from mjlab.rl import RslRlVecEnvWrapper
            from mjlab.viewer import ViserPlayViewer
            class Viewer(ViserPlayViewer):
                def reset_environment(self):
                    super().reset_environment()
                    initialize()
            class Wrapper(RslRlVecEnvWrapper):
                def step(self, actions):
                    result = super().step(actions)
                    if bool(result[2].any()):
                        viewer.pause()
                        status.content = '仿真提前终止，请重置'
                    return result
            server = viser.ViserServer(host='127.0.0.1',port=port)
            try:
                if server.get_port()!=port:
                    raise RuntimeError('Viser port occupied')
                server.gui.add_markdown(f'**C++ ONNX · 20000 · {case}**  \n等待 ready 再推杆，停稳后等待 ready_stopped')
                status = server.gui.add_markdown('初始化')
                @server.gui.add_button('推杆').on_click
                def push(_):
                    nonlocal requested
                    requested = True
                @server.gui.add_button('松杆').on_click
                def release(_):
                    nonlocal requested
                    requested = False
                viewer = Viewer(Wrapper(env),action,viser_server=server)
                viewer.reset_environment()
                viewer.run()
            finally:
                server.stop()
            return
        env.reset()
        initialize()
        peak = torch.zeros(n,device=env.device)
        cap = torch.zeros_like(peak)
        physics = sim.step
        def physics_step():
            physics()
            f = sim.data.qfrc_actuator[:,dofs].abs()
            peak.copy_(torch.maximum(peak,f.amax(1)))
            cap.add_((f>=39.999).sum(1))
        sim.step = physics_step
        xy = [sim.data.qpos[:,:2].clone()]
        speeds, tilts, failures, phases = [],[],[],[]
        for t in range(1850):
            requested = 250<=t<850 or 1150<=t<1550
            _,_,term,timeout,_ = env.step(action(None))
            phases.append(action.phases)
            failures.append((term|timeout).clone())
            xy.append(sim.data.qpos[:,:2].clone())
            speeds.append(robot.data.root_link_lin_vel_w[:,:2].norm(dim=1))
            tilts.append(torch.rad2deg(torch.acos((1-2*sim.data.qpos[:,4:6].square().sum(1)).clamp(-1,1))))
            if t==249:
                early_peak,early_cap = peak.clone(),cap.clone()
            if t%250==249:
                print(f'{t+1}/1850 ticks, {n} cases',flush=True)
        xy,speeds,tilts,failures = [torch.stack(x).cpu().numpy() for x in (xy,speeds,tilts,failures)]
        phases = np.array(phases)
        if stress:
            work = work/'stress'
            work.mkdir(exist_ok=True)
        np.savez_compressed(work/'trace.npz',xy=xy,speed=speeds,tilt=tilts,failed=failures,phase=phases)
        passed = 0
        with (work/'summary.csv').open('w',newline='') as out:
            w = csv.writer(out)
            w.writerow(['case','result','drift2s_cm','tilt2s_deg','ankle5s_nm','cap5s_axis_samples',
                        'dx_first6','dx_next6','stop_s','restart_dx','second_stop_s','peak_nm','cap_axis_samples'])
            for i,c in enumerate(cases):
                def settle(t):
                    run = 0
                    for j in range(t,t+300):
                        run = run+1 if speeds[j,i]<=.03 and phases[j,i] in ('braking','stopped','ready_stopped') else 0
                        if run==25:
                            return (j+1-t)/50
                    return None
                a,b = settle(850),settle(1550)
                x = xy[:,i,0]
                f,g,h = x[550]-x[250],x[850]-x[550],x[1550]-x[1150]
                drift = 100*np.linalg.norm(xy[:101,i]-xy[0,i],axis=1).max()
                result = 'pass'
                if failures[:,i].any():
                    result = 'terminated@%.2f'%((failures[:,i].argmax()+1)/50)
                elif speeds[225:250,i].max()>.05 or tilts[225:250,i].max()>5:
                    result = 'unstable_start'
                elif f<.3 or g<.5 or h<.3:
                    result = 'insufficient_progress'
                elif not a or not b or any(speeds[j-25:j,i].max()>.03 or phases[j-1,i]!='ready_stopped' for j in (1150,1850)):
                    result = 'unstable_stop'
                passed += result=='pass'
                row = [c[0],result,drift,tilts[:100,i].max(),float(early_peak[i]),int(early_cap[i]),f,g,a,h,b,float(peak[i]),int(cap[i])]
                if result.startswith('terminated'):
                    row[2:] = [None]*(len(row)-2)
                w.writerow(row)
                print(*[round(float(v),3) if isinstance(v,(float,np.floating)) else v for v in row])
        print(f'C++ ONNX {passed}/{n} pass',work/'summary.csv')
        if passed!=n:
            raise SystemExit(3)
    finally:
        engine.close()
        env.close()

if __name__=='__main__':
    main(Path(sys.argv[1]),int(sys.argv[2]),sys.argv[3])

"""Compare first neutral model targets for the same three offline states.
This is a sensitivity probe, not commanded motion or a locomotion success test.
Needs Python onnxruntime for the legacy 490-input ONNX only. The 22000
controller calls the same native C++ bridge as the MuJoCo tests.
"""
import argparse
import hashlib
from pathlib import Path
import numpy as np
import onnxruntime as ort
import yaml

from incident_replay import recorded_pose
from replay_observations import filtered_imu, table
from handoff_trial import Native, joints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows', type=Path)
    parser.add_argument('independent', type=Path)
    args = parser.parse_args()
    base = Path('src/jljwholebody_deploy/config/policies')
    profile = base / yaml.safe_load((base/'active.yaml').read_text())['active_profile']
    cfg = yaml.safe_load(profile.read_text())['policy_profile']
    model = profile.parent/cfg['model_path']
    if (hashlib.sha256(model.read_bytes()).hexdigest() !=
            '428aaca5561c625307619f6cb0eb4a5298b628624ea739450836665deab76b5d'
            or cfg['joint_names'] != [j['name'] for j in joints]
            or cfg['observation_history_length'] != 5 or cfg['observation_layout'] != 'term_major'):
        raise ValueError('unexpected legacy model or joint ordering')
    pose = np.array(cfg['default_joint_positions'])
    scale = np.array([cfg['action_scale'][n] for n in cfg['joint_names']])
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = opts.inter_op_num_threads = 1
    net = ort.InferenceSession(str(model), opts, providers=['CPUExecutionProvider'])

    def loco_target(q, v, obs):
        # Matches WholebodyObservationHistory::update_term at reset. Stand
        # command gives zero phase and the previous action is cleared.
        frame = [obs[:3], obs[3:6], np.zeros(3), np.zeros(2), q-pose, v, np.zeros(29)]
        z = np.concatenate([np.tile(f, 5) for f in frame]).astype(np.float32)[None]
        action = net.run(None, {net.get_inputs()[0].name: z})[0][0]
        return pose + np.clip(action, -5, 5)*scale

    def mimic_target(q, v, obs):
        engine = Native(Path.cwd(), 1)
        try:
            engine.reset()
            targets, phase, frame = engine.infer(np.r_[q,v,obs][None], 0.)
            if frame[0]!=0 or phase[0]!='standing':
                raise ValueError('unexpected goal')
            return targets[0]
        finally:
            engine.close()

    for index, path in enumerate([args.windows/'switch_01', args.windows/'switch_02',
                                  args.independent/'switch_01'], 1):
        qv, _ = recorded_pose(path)
        t, inp = filtered_imu(table(path/'imu.csv'))
        obs = inp[np.searchsorted(t, 0., side='right')-1]
        aligned = obs.copy()
        aligned[3:5] *= -1.
        for name, fn in [('loco', loco_target), ('22000', mimic_target)]:
            orig = fn(qv[:,0], qv[:,1], obs)
            new = fn(qv[:,0], qv[:,1], aligned)
            d = np.rad2deg(abs(orig-new))[:15]
            if not np.isfinite(d).all():
                raise ValueError('non-finite target')
            print(index, name, 'max_deg', round(d.max(),3), cfg['joint_names'][d.argmax()],
                  'rms_deg', round(np.sqrt((d**2).mean()),3), 'ankle_delta_deg', d[[4,10]].round(3))


if __name__ == '__main__':
    main()

import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import torch
from supermimic.envs.mdp.motion_library import MotionLibrary


def pack(bundle, refs):
    profile = bundle / 'profile.yaml'
    p = json.loads(profile.read_text())
    assert p['schema_version'] == 1 and p['raw_action_clip'] == 5
    manifest = json.loads((refs/'clip_manifest.json').read_text())
    assert manifest.pop('walk')['push_frame'] == 195
    files = [refs/f'{key}.npz' for key in ['walk', *manifest]]
    import hashlib
    for path in files:
        with np.load(path) as clip:
            assert float(clip['fps'].item()) == 50
            assert [str(n).split('/')[-1].removesuffix('_joint') for n in clip['joint_names']] == [j['name'] for j in p['joints']]
        p['source_sha256'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    lib = MotionLibrary(files, ('pelvis',), np.array([j['default_position'] for j in p['joints']]), device='cpu')
    walk = lib.goal_window(torch.arange(lib.clips[0].length), 10)
    np.testing.assert_allclose(walk.numpy(), np.fromfile(bundle/'goals.f32','<f4').reshape(-1,680), atol=1e-5)
    chunks = [walk]
    total = len(walk)
    stops = []
    for clip, (name, info) in zip(lib.clips[1:], manifest.items(), strict=True):
        seam = info['join_frame']
        stop = lib.goal_window(torch.arange(clip.start+seam, clip.end), 10)
        assert len(stop)>25
        a, b = stop[-1,:68], walk[0,:68]
        u = ((torch.arange(100)[:,None] + torch.arange(10))/100).clamp_max(1)[...,None]
        transfer = torch.lerp(a,b,u.square()*(3-2*u))
        transfer[...,29:58] = (b[:29]-a[:29])*3*u*(1-u)
        transfer[...,66:67] = (b[67]-a[67])*3*u*(1-u)
        stops.append(dict(name=name,join=seam,begin=total,end=total+len(stop)-1,restart=total+len(stop)))
        chunks.extend([stop,transfer.reshape(100,680)])
        total += len(stop)+100
    goals = torch.cat(chunks)
    assert torch.isfinite(goals).all()
    goals.numpy().astype('<f4').tofile(bundle/'goals.f32')
    p.update(schema_version=2, controller='stick_v1', walk_frames=len(walk), stops=stops, frame_count=total)
    profile.write_text(json.dumps(p,indent=2,allow_nan=False)+'\n')
    print('Packed stick_v1', total, 'frames')


if __name__ == '__main__':
    from export_jlj_walk_14000 import export
    work, checkpoint = map(Path,sys.argv[1:])
    refs = work/'refs'
    motion = refs/'walk.npz'
    with np.load(motion) as clip:
        frames = len(clip['joint_pos'])
    export(SimpleNamespace(checkpoint=checkpoint, motion=motion, output=work/'export',
        template=work/'profile.json', xml=Path(os.environ['A00_XML_PATH']), device='cuda:0',
        iteration=20000, frames=frames, name='stick_20000', ankle_limit=40,
        native_checker=work/'check_policy', allow_reference_swap=True))
    pack(work/'export/bundle', refs)

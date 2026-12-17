#!/usr/bin/env bash
set -euo pipefail
umask 077
dir=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$dir/../../../.." && pwd)
host=${A00_HOST:?}
kit=${A00_KIT:?}
[[ "$kit" =~ ^/[a-zA-Z0-9_./-]+$ ]] || exit 2
dest=$(mktemp -d "$HOME/Desktop/stick20000_review.XXXXXX")
echo "Local output $dest"
sock=$(mktemp -d)
trap 'ssh -S "$sock/s" -O exit "$host" >/dev/null 2>&1 || true; rmdir "$sock" || true' EXIT
ssh -M -N -f -o ServerAliveInterval=20 -o ConnectTimeout=15 -S "$sock/s" "$host"
remote() { ssh -S "$sock/s" -o BatchMode=yes "$host" "$@"; }
cd "$dest"
mkdir private review
token=$(basename "$dest")
remote "set -e; cd '$kit'; sha256sum --quiet -c native.sha256 >&2; cd \"\$(cat backup_path)\"; sha256sum --quiet -c SHA256SUMS >&2; tar -cf - SHA256SUMS training.tar.gz ckpt_0020000.pt config.json stick_refs.tar.gz" | tar -xf - -C private
(cd private; sha256sum -c SHA256SUMS)
remote "set -e; cd '$kit'; tar -czf - export/bundle export/stick_20000_export_check.json export/stick_20000_validation_vectors.f32 export.log summary.csv trace.npz native.sha256 refs" | tar -xzf - -C review
(cd review; grep -E '  (export/bundle/|refs/)' native.sha256 | sha256sum -c -)
python3 - <<'PY'
from pathlib import Path
import json,hashlib,csv
p=json.loads(Path('review/export/bundle/profile.yaml').read_text())
sha=hashlib.sha256()
with open('private/ckpt_0020000.pt','rb') as f:
    for b in iter(lambda:f.read(1048576),b''): sha.update(b)
if p['source_sha256'].get('ckpt_0020000.pt') != sha.hexdigest(): raise SystemExit('Checkpoint mismatch')
if p['controller']!='stick_v1' or p['frame_count']!=2300 or p['raw_action_clip']!=5 or p['action_scale']!=.18: raise SystemExit('Bad profile')
if [j['effort_limit'] for j in p['joints'] if 'ankle' in j['name']] != [40]*4: raise SystemExit('Bad ankle limits')
rows=list(csv.DictReader(open('review/summary.csv')))
if len(rows)!=17 or len({r['case'] for r in rows})!=17 or any(r['result']!='pass' for r in rows): raise SystemExit('Baseline inconsistent')
print('Verified 20000 checkpoint, four ankle limits and 17 baseline tests')
PY
bash "$dir/offline_verify.sh" "$dest/review/export/bundle" | tee review/ros_check.log
tar -cf - -C "$dir" run_stress.sh replay.py stress.py | remote "set -e; cd '$kit'; run=\$(mktemp -d \"\$PWD/pressure.XXXXXX\"); tar -xf - -C \"\$run\"; bash \"\$run/run_stress.sh\"; tar -czf - -C \"\$run\" stress pressure.log > \"\$run/results.tgz\"; echo \"\$run\" > '$kit'/collect_${token}"
remote "set -e; cat \"\$(cat '$kit/collect_${token}')/results.tgz\"" | tar -xzf - -C review
git -C "$repo" archive --format=tar.gz HEAD > review/deployment-src.tar.gz
git -C "$repo" rev-parse HEAD > review/commit.txt
cp "$dir/README.md" review/
cp "$dir/交接说明.md" review/
(cd review; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS; sha256sum --quiet -c SHA256SUMS)
tar -czf stick_20000_OFFLINE_REVIEW.tar.gz review
tar -dzf stick_20000_OFFLINE_REVIEW.tar.gz
echo "$dest/stick_20000_OFFLINE_REVIEW.tar.gz"
echo 'Training backup stays in private/. This archive is for offline review only.'

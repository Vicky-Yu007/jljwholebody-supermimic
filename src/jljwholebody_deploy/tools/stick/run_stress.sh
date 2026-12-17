#!/usr/bin/env bash
# Called from a new subdirectory under the previously verified native audit.
set -euo pipefail
run=$(cd "$(dirname "$0")" && pwd)
kit=$(dirname "$run")
cd "$kit"
sha256sum --quiet -c native.sha256
backup=$(cat backup_path)
(cd "$backup" && sha256sum -c SHA256SUMS)
for x in export refs policy.so; do ln -s "$kit/$x" "$run/$x"; done
cd "$kit/frozen/source"
gpu=$(nvidia-smi -i 2 --query-gpu=uuid --format=csv,noheader)
[[ $gpu == GPU-* ]]
export CUDA_VISIBLE_DEVICES="$gpu" PYTHONPATH="$PWD/src:$run:$kit" A00_ANKLE_LIMIT=40
export A00_XML_PATH="$PWD/src/supermimic/envs/assets/a00bot/A00_robot_mujoco.xml"
export LD_LIBRARY_PATH="$kit/onnxruntime/lib:$kit/yaml-lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
echo "GPU 2 $gpu | $run"
rc=0
"$HOME/SuperMimic-90Nm/.venv/bin/python" -u "$run/replay.py" "$run" 0 fixed stress 2>&1 | tee "$run/pressure.log" || rc=$?
[[ $rc == 0 || $rc == 3 ]] || exit "$rc"
test -s "$run/stress/summary.csv"
echo "$run" > "$kit/latest_pressure"
echo "Finished, results in $run/stress/summary.csv. Failed cases remain in the report."

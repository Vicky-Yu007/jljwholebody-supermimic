#!/usr/bin/env bash
set -euo pipefail
kit=$(cd "$(dirname "$0")" && pwd)
job=$(dirname "$kit")
mode=$1
py="$HOME/SuperMimic-90Nm/.venv/bin/python"
if [[ $mode == audit ]]; then
  cd "$kit"
  sha256sum --quiet -c upload.sha256
  input="$job/logs/a00_stick_stand_from18000"
  save=$(mktemp -d "$job/backup_stick_20000.XXXXXX")
  echo "Backup $save"
  cp -p "$input"/{ckpt_0020000.pt,config.json} "$save/"
  cmp "$input/ckpt_0020000.pt" "$save/ckpt_0020000.pt"
  cmp "$input/config.json" "$save/config.json"
  tar --exclude=__pycache__ -C "$job" -czf "$save/training.tar.gz" source data backup/train.py backup/restore_config.py backup/stand.patch
  tar -C "$job" -dzf "$save/training.tar.gz"
  tar -czf "$save/stick_refs.tar.gz" refs
  tar -dzf "$save/stick_refs.tar.gz"
  (cd "$save"; sha256sum config.json ckpt_0020000.pt *.tar.gz > SHA256SUMS; sha256sum -c SHA256SUMS)
  echo "$save" > "$kit/backup_path"
  echo "$save" > "$job/latest_verified_stick_backup"
  echo "Backup verified $save"
  mkdir "$kit/frozen"
  tar -xzf "$save/training.tar.gz" -C "$kit/frozen"
fi
gpu=$(nvidia-smi -i 2 --query-gpu=uuid --format=csv,noheader)
[[ "$gpu" == GPU-* ]]
cd "$kit/frozen/source"
export CUDA_VISIBLE_DEVICES="$gpu" PYTHONPATH="$PWD/src:$kit" A00_ANKLE_LIMIT=40
export A00_XML_PATH="$PWD/src/supermimic/envs/assets/a00bot/A00_robot_mujoco.xml"
export LD_LIBRARY_PATH="$kit/onnxruntime/lib:$kit/yaml-lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
echo "GPU 2 $gpu | $kit"
if [[ $mode == viewer ]]; then
  (cd "$kit"; sha256sum --quiet -c native.sha256)
  exec "$py" -u "$kit/replay.py" "$kit" 19301 "${2:-fixed}"
fi
"$py" -c 'import torch,onnx; assert torch.cuda.is_available(); print(torch.cuda.get_device_name(0))'
flags=(-std=c++17 -O2 -I"$kit/include" -I"$kit/onnxruntime/include" -I"$kit/yaml-include")
g++ "${flags[@]}" -shared -fPIC "$kit"/{bridge,supermimic_policy,wholebody_policy}.cpp \
  -L"$kit/onnxruntime/lib" -lonnxruntime -L"$kit/yaml-lib" -lyaml-cpp -o "$kit/policy.so"
g++ "${flags[@]}" "$kit"/{check_jlj_walk_18000,wholebody_policy}.cpp \
  -L"$kit/onnxruntime/lib" -lonnxruntime -o "$kit/check_policy"
"$py" -u "$kit/pack.py" "$kit" "$save/ckpt_0020000.pt" 2>&1 | tee "$kit/export.log"
(cd "$kit"; sha256sum export/bundle/* policy.so replay.py refs/* > native.sha256; sha256sum --quiet -c native.sha256)
echo "$kit" > "$job/latest_stick_native"
"$py" -u "$kit/replay.py" "$kit" 0 fixed 2>&1 | tee "$kit/audit.log"

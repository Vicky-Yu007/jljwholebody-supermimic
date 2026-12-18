#!/usr/bin/env bash
set -euo pipefail
b=$(cd "$(dirname "$0")" && pwd)
root=$(realpath "$b/../..")
py=${PYTHON:-python3}
export ORT_ROOT=${ORT_ROOT:-"$root/third_party/onnxruntime-linux-x64-1.22.0"}
export LD_LIBRARY_PATH="$ORT_ROOT/lib:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1
assets=$(realpath "${1:?closed_loop asset directory required}")
out=$(mktemp -d "$assets/fixedcheck.XXXXXX")
echo "$out"
cd "$out"
ln -s "$assets"/{init.npz,model.mjb,config,protocol.csv} "$root/src" .
mkdir export
ln -s "$root/src/jljwholebody_deploy/config/policies/supermimic/stick_22000" export/bundle
sha256sum -c "$b/assets.sha256"
bash "$b/build.sh"
for mode in fixed settled; do
  "$py" -Bu "$b/handoff.py" "$mode" -.04 1 > "$mode.csv"
done
"$py" "$b/report_handoff.py"

#!/usr/bin/env bash
set -euo pipefail
b=$(cd "$(dirname "$0")" && pwd)
assets=$(realpath "${1:?provide the private closed_loop directory}")
export ORT_ROOT=${ORT_ROOT:-"$b/../../third_party/onnxruntime-linux-x64-1.22.0"}
export LD_LIBRARY_PATH="$ORT_ROOT/lib:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1
py=${PYTHON:-python3}
out=$(mktemp -d "$assets/cpp44.XXXXXX")
echo "$out"
cd "$out"
ln -s "$assets"/{init.npz,model.mjb,config,protocol.csv} .
mkdir -p export/bundle
ln -s "$assets"/export/bundle/{policy.onnx,policy.onnx.data,goals.f32} export/bundle/
"$py" - "$assets/export/bundle/profile.yaml" <<'PY'
import json,sys,pathlib
p=pathlib.Path(sys.argv[1]).read_text()
data=json.loads(p)
assert data["schema_version"]==2
if "feedback_compensation" not in data:
    p=p.replace("{",'{\n  "feedback_compensation": true,',1)
pathlib.Path("export/bundle/profile.yaml").write_text(p)
PY
sha256sum -c "$b/assets.sha256"
bash "$b/build.sh"
"$py" -Bu "$b/acceptance.py" | tee final.csv
"$py" "$b/report.py" final.csv

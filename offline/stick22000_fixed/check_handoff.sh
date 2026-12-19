#!/usr/bin/env bash
# Run in a new output directory. No ROS, CAN or hardware access.
set -euo pipefail
b=$(cd "$(dirname "$0")" && pwd)
root=$(realpath "$b/../..")
py=$(command -v "${PYTHON:-python3}") || { echo 'Set PYTHON to your simulation interpreter' >&2; exit 2; }
[[ "$py" = /* ]] || py="$PWD/$py"
if (( $# != 1 )); then
  echo "Usage: bash $0 DIRECTORY_CONTAINING_model.mjb_AND_init.npz" >&2
  exit 2
fi
assets=$(realpath -e "$1")
for name in model.mjb init.npz; do
  [[ -s "$assets/$name" ]] || { echo "Missing private simulation asset: $assets/$name" >&2; exit 2; }
done
case "$(uname -m)" in
  x86_64|amd64) arch=x64 ;;
  aarch64|arm64) arch=aarch64 ;;
  *) echo 'Unsupported architecture' >&2; exit 2 ;;
esac
ort=${ORT_ROOT:-${ONNXRUNTIME_ROOT:-"$root/third_party/onnxruntime-linux-$arch-1.22.0"}}
[[ -r "$ort/include/onnxruntime_cxx_api.h" && -r "$ort/lib/libonnxruntime.so" ]] ||
  { echo 'Set ONNXRUNTIME_ROOT to the extracted ONNX Runtime 1.22.0 C++ package' >&2; exit 2; }
ORT_ROOT=$(realpath "$ort")
export ORT_ROOT LD_LIBRARY_PATH="$ORT_ROOT/lib:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1
export PYTHONNOUSERSITE=1
unset PYTHONOPTIMIZE
"$py" -B -c 'import mujoco, numpy, yaml; print("MuJoCo", mujoco.__version__, "NumPy", numpy.__version__, "PyYAML", yaml.__version__)'
outbase=${HANDOFF_OUTPUT_DIR:-"$root/log"}
mkdir -p "$outbase"
out=$(mktemp -d "$(realpath "$outbase")/fixedcheck.XXXXXX")
echo "Audit directory: $out"
cd "$out"
ln -s "$assets"/{init.npz,model.mjb} "$b/protocol.csv" "$root/src" .
ln -s "$root/src/jljwholebody_hardware/config" config
mkdir export
ln -s "$root/src/jljwholebody_deploy/config/policies/supermimic/stick_22000" export/bundle
sha256sum -c "$b/assets.sha256"
bash "$b/build.sh"
# Collect every suite even when an earlier simulation fails. Never allow a
# later success to erase a failed subprocess or a failed CSV validation.
failed=0
echo "Starting 15 fixed damping checks"
"$py" -Bu "$b/startup_test.py" > startup.csv || failed=1
for mode in fixed settled; do
  echo "Starting $mode, 44 cases. Progress: wc -l '$out/$mode.csv' (45 with header)"
  "$py" -Bu "$b/handoff.py" "$mode" -.04 1 > "$mode.csv" || failed=1
done
echo "Starting 18 additional release and restart cases"
"$py" -Bu "$b/release_test.py" > release.csv || failed=1
"$py" -B "$b/report_handoff.py" || failed=1
echo "Starting 33 long-stand cases. Progress: wc -l '$out/stand30.csv' (34 with header)"
"$py" -Bu "$b/stand30.py" > stand30.csv || failed=1
"$py" -B "$b/report_stand30.py" stand30.csv || failed=1
echo "Starting 3 extended neutral holds before the second push"
STAND_TRACE_DIR=${STAND_TRACE_DIR:+"$STAND_TRACE_DIR/longpause"} "$py" -Bu "$b/stand30.py" --long-pause > longpause.csv || failed=1
"$py" -B "$b/report_stand30.py" --long-pause || failed=1
echo "Starting 30 s continuous forward push and restart"
"$py" -Bu "$b/straight_test.py" > straight.csv || failed=1
"$py" -B "$b/report_extra.py" || failed=1
exit "$failed"

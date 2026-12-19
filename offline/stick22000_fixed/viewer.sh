#!/usr/bin/env bash
# Open a previously tested, locally compiled simulation. No ROS or CAN access.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(realpath "$here/../..")
if (( $# != 1 )); then
  echo "Usage: bash $0 /path/to/fixedcheck.XXXXXX" >&2
  exit 2
fi
run=$(realpath -e "$1")
py=$(command -v "${PYTHON:-python3}") || { echo 'Set PYTHON to your simulation interpreter' >&2; exit 2; }
[[ "$py" = /* ]] || py="$PWD/$py"
case "$(uname -m)" in
  x86_64|amd64) arch=x64 ;;
  aarch64|arm64) arch=aarch64 ;;
  *) echo 'Unsupported architecture' >&2; exit 2 ;;
esac
ort=${ORT_ROOT:-${ONNXRUNTIME_ROOT:-"$root/third_party/onnxruntime-linux-$arch-1.22.0"}}
[[ -r "$ort/lib/libonnxruntime.so" ]] || { echo 'Set ORT_ROOT or ONNXRUNTIME_ROOT to the ONNX Runtime C++ package directory' >&2; exit 2; }
ORT_ROOT=$(realpath "$ort")
export ORT_ROOT LD_LIBRARY_PATH="$ORT_ROOT/lib:${LD_LIBRARY_PATH:-}" OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1
unset PYTHONOPTIMIZE
cd "$run"
if ! [[ src -ef "$root/src" && export/bundle -ef "$root/src/jljwholebody_deploy/config/policies/supermimic/stick_22000" ]]; then
  echo "Please use the output of check_handoff.sh from this checkout." >&2
  exit 2
fi
for file in startup.csv straight.csv fixed.csv settled.csv release.csv stand30.csv longpause.csv libfeedback.so mit.so takeover.so policy.so; do
  [[ -s "$file" ]] || { echo "Audit incomplete, missing $file" >&2; exit 2; }
done
sha256sum -c "$here/assets.sha256"
sha256sum -c "$root/tools/stick22000.sha256"
"$py" -B "$here/report_extra.py"
"$py" -B "$here/report_handoff.py"
"$py" -B "$here/report_stand30.py"
"$py" -B "$here/report_stand30.py" --long-pause
"$py" -B -c 'import viser' || { echo "Install with: $py -m pip install viser==1.1.1" >&2; exit 2; }
exec "$py" -Bu "$here/viewer.py" --port "${VISER_PORT:-18096}"

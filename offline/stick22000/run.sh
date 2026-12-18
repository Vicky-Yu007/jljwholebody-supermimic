#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "${1:?Pass the local simulation asset directory}"
sha256sum -c "$here/assets.sha256"
out=$(mktemp -d "$PWD/check.XXXXXX")
echo "$out"
ln -s "$PWD"/{export,model.mjb,init.npz,config,mit.so,policy.so,protocol.csv} "$out/"
cd "$out"
export OPENBLAS_NUM_THREADS=1
"${PYTHON:-python3}" -Bu "$here/acceptance.py" | tee results.csv
"${PYTHON:-python3}" "$here/report.py" results.csv

#!/usr/bin/env bash
set -euo pipefail
base=$(cd "$(dirname "$0")" && pwd)
cd "$base/../../src/jljwholebody_deploy/config/policies/supermimic/stick_22000"
tmp=$(mktemp .onnx.XXXXXX)
trap 'rm -f "$tmp"' EXIT
cat policy.onnx.data.part0{0..5} > "$tmp"
echo "d93a85328c7361c82a5ff12d06f58f514ae658a31507d350d640306b6cdefbe7  $tmp" | sha256sum -c -
if test -e policy.onnx.data; then cmp "$tmp" policy.onnx.data; else chmod 644 "$tmp"; mv "$tmp" policy.onnx.data; fi
sed -n 's|  export/bundle/|  |p' "$base/assets.sha256" | sha256sum -c -

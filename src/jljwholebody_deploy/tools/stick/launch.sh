#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/../.." && pwd)
local_files=${A00_OUTPUTS:?set A00_OUTPUTS}
host=${A00_HOST:?set A00_HOST}
job=${A00_JOB:?set A00_JOB}
[[ "$job" =~ ^/[a-zA-Z0-9_./-]+$ ]] || exit 2
ssh_opts=(-o ConnectTimeout=15 -o ServerAliveInterval=20 -o ExitOnForwardFailure=yes)
case ${1:-audit} in
  viewer)
    port=${A00_LOCAL_PORT:-18091}
    pose=${2:-fixed}
    [[ $port =~ ^[0-9]{4,5}$ && $pose =~ ^[a-z0-9+/_-]+$ ]] || exit 2
    echo "Viser http://127.0.0.1:$port/"
    exec ssh "${ssh_opts[@]}" -L "127.0.0.1:$port:127.0.0.1:19301" "$host" "
      set -e; kit=\$(cat '$job/latest_stick_native'); exec bash \"\$kit/cloud.sh\" viewer '$pose'"
    ;;
  results)
    exec ssh "${ssh_opts[@]}" "$host" "set -e; cd '$job'; cat latest_verified_stick_backup; cd \"\$(cat latest_stick_native)\"; pwd; if test -s summary.csv; then cat summary.csv; else tail -n 8 audit.log; fi"
    ;;
  audit) ;;
  *) exit 2 ;;
esac
ort=${ONNXRUNTIME_ROOT:-$HOME/jljwholebody-supermimic/third_party/onnxruntime-linux-x64-1.22.0}
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cp "$here"/{bridge.cpp,pack.py,replay.py,cloud.sh} "$tmp/"
cp "$local_files"/{a00_joystick_robust.py,a00_takeover_pitch_audit.py,export_jlj_walk_14000.py,check_jlj_walk_18000.cpp} "$tmp/"
cp -r "$local_files/a00_joystick_fast_refs" "$tmp/refs"
cp "$pkg/src/"{supermimic_policy.cpp,wholebody_policy.cpp} "$tmp/"
cp -a "$pkg/include" "$tmp/"
cp "$pkg/config/policies/supermimic/bundle/profile.yaml" "$tmp/profile.json"
mkdir -p "$tmp"/{onnxruntime/lib,yaml-include,yaml-lib}
cp -a "$ort/include" "$tmp/onnxruntime/"
cp -a "$ort/lib"/libonnxruntime.so* "$tmp/onnxruntime/lib/"
cp -a /usr/include/yaml-cpp "$tmp/yaml-include/"
yaml_lib=/usr/lib/x86_64-linux-gnu/libyaml-cpp.so
cp -L "$yaml_lib" "$tmp/yaml-lib/libyaml-cpp.so"
soname=$(objdump -p "$yaml_lib" | awk '$1=="SONAME"{print $2}')
[[ $soname == libyaml-cpp.so.* ]]
ln -s libyaml-cpp.so "$tmp/yaml-lib/$soname"
(cd "$tmp"; find . -type f ! -name upload.sha256 -print0 | sort -z | xargs -0 sha256sum > upload.sha256)
tar -czf - -C "$tmp" . | ssh "${ssh_opts[@]}" "$host" "
  set -eu
  kit=\$(mktemp -d '$job/native20000.XXXXXX')
  echo \"验收目录 \$kit\"
  tar -xzf - -C \"\$kit\"
  exec bash \"\$kit/cloud.sh\" audit"

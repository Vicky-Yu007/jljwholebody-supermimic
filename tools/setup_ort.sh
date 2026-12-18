#!/usr/bin/env bash
# Restore the exact Linux x86-64 archive used by the reference build.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $(uname -m) == x86_64 && $# -le 1 ]] || { echo 'Expected Linux x86_64 and optional absolute path to 1.22.0 .tgz'; exit 2; }
name=onnxruntime-linux-x64-1.22.0
dst="$PWD/third_party/$name"
if [[ -e $dst || -L $dst ]]; then
  echo "Already present: $dst. Verify before reuse; refusing to overwrite."
  exit 2
fi
tmp=$(mktemp -d "$PWD/third_party/.ort.XXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
if [[ $# == 1 ]]; then
  cp -- "$1" "$tmp/$name.tgz"
else
  curl --fail --location --retry 3 --proto '=https' --proto-redir '=https' \
    -o "$tmp/$name.tgz" "https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/$name.tgz"
fi
cd "$tmp"
echo "8344d55f93d5bc5021ce342db50f62079daf39aaafb5d311a451846228be49b3  $name.tgz" | sha256sum -c -
tar -xzf "$name.tgz"
test -f "$name/include/onnxruntime_cxx_api.h"
test -r "$name/lib/libonnxruntime.so.1"
mv -T "$name" "$dst"
echo "Installed $dst"

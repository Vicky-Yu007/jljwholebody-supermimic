#!/usr/bin/env bash
# Standalone diagnostic. No deployment launch, motor enable or configuration.
set -euo pipefail
umask 077
export PATH=/usr/bin:/bin:/usr/sbin:/sbin LC_ALL=C.UTF-8
unset PYTHONPATH PYTHONHOME LD_PRELOAD LD_LIBRARY_PATH
entry=$(readlink -f -- "${BASH_SOURCE[0]}")
cd -- "$(dirname -- "$entry")/.."
exec /usr/bin/python3 -IBu tools/bench22000/bench.py "$@"

#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$root/scripts/go2_fixed_batch/scripts/run_compare.py" --root "$root" --interface "${1:-eth1}" "${@:2}"

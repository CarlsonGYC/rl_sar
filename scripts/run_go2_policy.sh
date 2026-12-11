#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
exec ./cmake_build/bin/rl_real_go2 "${1:-eth1}"

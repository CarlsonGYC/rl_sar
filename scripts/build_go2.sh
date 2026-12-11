#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cmake -S src/rl_sar -B cmake_build -DUSE_CMAKE=ON -DENABLE_ONNX_ON_JETSON=ON -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build cmake_build --target rl_real_go2 policy_smoke -j4

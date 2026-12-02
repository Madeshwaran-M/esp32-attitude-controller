#!/usr/bin/env bash
# Host build, unit tests, closed-loop sim, then redraw docs/img if matplotlib
# is installed.
set -euo pipefail
cd "$(dirname "$0")/.."

cmake -S host -B build-host -DCMAKE_BUILD_TYPE=Release "$@"
cmake --build build-host -j"$(nproc)"
ctest --test-dir build-host --output-on-failure

if python3 -c "import matplotlib" 2>/dev/null; then
  python3 tools/plot.py build-host/sim_out docs/img
else
  echo "matplotlib not found: skipping plots (pip install matplotlib)"
fi

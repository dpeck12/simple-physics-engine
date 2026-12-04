#!/usr/bin/env bash
# Build in Release under Linux (WSL) and run the benchmark.
# From Windows:  wsl -d Ubuntu -- bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/bench-wsl.sh
set -euo pipefail
src="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="$HOME/spe-build"
cmake -S "$src" -B "$out" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$out" -j --target spe_bench > /dev/null
echo "cpu: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs), $(nproc) logical cores"
echo "compiler: $(c++ --version | head -1), CMAKE_BUILD_TYPE=Release"
echo
"$out/spe_bench"

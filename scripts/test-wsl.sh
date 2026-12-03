#!/usr/bin/env bash
# Build and run the tests under Linux (WSL), with the build directory on the Linux side.
# From Windows:  wsl -d Ubuntu -- bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/test-wsl.sh
set -euo pipefail
src="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="$HOME/spe-build"
cmake -S "$src" -B "$out" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out" -j
"$out/spe_tests"

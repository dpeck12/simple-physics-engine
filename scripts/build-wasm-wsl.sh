#!/usr/bin/env bash
# Compile the engine to WebAssembly and copy it to engine/spe_wasm.js (one self-contained file).
# Needs the Emscripten SDK in ~/emsdk (scripts/setup-emsdk-wsl.sh installs it).
# From Windows:  wsl -d Ubuntu -- bash /mnt/c/Users/DanPeck/simple-physics-engine/scripts/build-wasm-wsl.sh
set -euo pipefail
src="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="$HOME/spe-wasm"
if [ ! -f "$HOME/emsdk/emsdk_env.sh" ]; then
  echo "Emscripten not found in ~/emsdk. Run scripts/setup-emsdk-wsl.sh first." >&2
  exit 1
fi
source "$HOME/emsdk/emsdk_env.sh" > /dev/null
emcmake cmake -S "$src" -B "$out" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$out" -j
cp "$out/spe_wasm.js" "$src/engine/spe_wasm.js"
ls -l "$src/engine/spe_wasm.js"

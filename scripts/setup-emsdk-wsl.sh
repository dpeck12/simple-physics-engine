#!/usr/bin/env bash
# One-time: install the Emscripten SDK (C++ to WebAssembly) into ~/emsdk under WSL. No admin rights needed.
# Remove it again with: rm -rf ~/emsdk
set -euo pipefail
version="${1:-3.1.74}"
if [ ! -d "$HOME/emsdk" ]; then
  git clone --depth 1 https://github.com/emscripten-core/emsdk.git "$HOME/emsdk"
fi
cd "$HOME/emsdk"
./emsdk install "$version"
./emsdk activate "$version"
source ./emsdk_env.sh > /dev/null
emcc --version | head -1

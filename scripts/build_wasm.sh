#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/viz/public/wasm"
mkdir -p "$OUT"
emcc -std=c++17 -O2 \
  -I"$ROOT/core/include" \
  -I/usr/include/eigen3 \
  "$ROOT/core/src/fluids.cpp" \
  "$ROOT/core/src/params.cpp" \
  "$ROOT/core/src/dynamics.cpp" \
  "$ROOT/core/src/integrator.cpp" \
  "$ROOT/core/src/control.cpp" \
  "$ROOT/core/src/simulation.cpp" \
  "$ROOT/core/src/json.cpp" \
  "$ROOT/core/src/json_io.cpp" \
  "$ROOT/core/src/process.cpp" \
  "$ROOT/wasm/wasm_api.cpp" \
  -s MODULARIZE=1 \
  -s EXPORT_NAME=createSloshModule \
  -s EXPORTED_FUNCTIONS='["_slosh_run_json","_malloc","_free"]' \
  -s EXPORTED_RUNTIME_METHODS='["ccall","cwrap","UTF8ToString","stringToUTF8","lengthBytesUTF8"]' \
  -s ALLOW_MEMORY_GROWTH=1 \
  -s ENVIRONMENT=web,node \
  -o "$OUT/slosh.js"
echo "Wrote $OUT/slosh.js"

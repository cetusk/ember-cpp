#!/usr/bin/env bash
# Build the WebAssembly module for demo/ using Emscripten (em++).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT_DIR="${1:-$ROOT/demo}"
mkdir -p "$OUT_DIR"

# Emscripten >= 3.1.27 renamed TOTAL_STACK -> STACK_SIZE and lowered default stack to 64 KiB.
STACK_SETTING="STACK_SIZE"
EM_VER="$(em++ --version 2>/dev/null | head -n 1 | sed -nE 's/.* ([0-9]+\.[0-9]+\.[0-9]+).*/\1/p')"
if [ -n "$EM_VER" ]; then
  IFS='.' read -r em_maj em_min em_pat <<< "$EM_VER"
  if [ "$em_maj" -lt 3 ] || { [ "$em_maj" -eq 3 ] && [ "$em_min" -lt 1 ]; } || { [ "$em_maj" -eq 3 ] && [ "$em_min" -eq 1 ] && [ "$em_pat" -lt 27 ]; }; then
    STACK_SETTING="TOTAL_STACK"
  fi
fi

em++ -std=c++17 -O3 -DNDEBUG -Wall -Wextra -Wpedantic \
  -I"$ROOT/src" \
  "$ROOT/demo/wasm_entry.cpp" \
  -s MODULARIZE=1 \
  -s EXPORT_NAME=createEmberModule \
  -s ALLOW_MEMORY_GROWTH=1 \
  -s INITIAL_MEMORY=33554432 \
  -s "${STACK_SETTING}=2097152" \
  -s DISABLE_EXCEPTION_CATCHING=0 \
  -s EXPORTED_FUNCTIONS="['_ember_wasm_check_fp','_ember_wasm_run','_ember_wasm_run_multi','_ember_wasm_bake_last','_ember_wasm_clear_baked','_ember_wasm_run_baked','_ember_wasm_get_obj','_ember_wasm_get_soup','_malloc','_free']" \
  -s EXPORTED_RUNTIME_METHODS="['UTF8ToString','HEAPF64']" \
  -o "$OUT_DIR/ember_wasm.js"

echo "Built $OUT_DIR/ember_wasm.js and $OUT_DIR/ember_wasm.wasm"

#!/bin/sh
# Compiles the crash engine to WebAssembly for the project page.
# Usage: tools/build_web.sh <output folder>
set -e
cd "$(dirname "$0")/.."
emcc -O3 -std=c++17 -Iengine/include engine/apps/live_web.cpp engine/src/*.cpp \
  -s MODULARIZE=1 -s EXPORT_NAME=CrashEngine -s ALLOW_MEMORY_GROWTH=1 -s FILESYSTEM=0 -s DYNAMIC_EXECUTION=0 -s ENVIRONMENT=web,worker,node \
  -s EXPORTED_FUNCTIONS=_live_car,_live_drive,_live_moments,_live_answer,_live_values,_live_crash_share,_live_rarity,_live_count,_live_focus \
  -s EXPORTED_RUNTIME_METHODS=HEAPF32 -o "$1/crash-engine.js"
ls -la "$1"/crash-engine.*

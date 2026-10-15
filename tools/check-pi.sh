#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/pi4/Path Planning"
cmake -S "$SRC" -B "$SRC/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SRC/build" --parallel 2
ctest --test-dir "$SRC/build" --output-on-failure
python3 -m unittest discover -s "$ROOT/pi4/tests" -v
python3 -m compileall -q "$ROOT/pi4/tools" "$SRC/tools"

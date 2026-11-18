#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/pi4/Path Planning"
VISION="$ROOT/pi4/vision/detect"
cmake -S "$SRC" -B "$SRC/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SRC/build" --parallel 2
ctest --test-dir "$SRC/build" --output-on-failure
python3 -m unittest discover -s "$ROOT/pi4/tests" -v
python3 -m compileall -q "$ROOT/pi4/tools" "$SRC/tools"
# 视觉检测器：先只做语法编译 + 相机解析测试（合成图测试依赖的 PNG 在仓库里，
# 但 .venv 体积大且不入库，用 -x 排除；CI 上本来也没有 .venv）
python3 -m compileall -q -x '(\.venv|__pycache__)' "$VISION"
python3 "$VISION/tests/test_camera_spec.py"
python3 "$VISION/tests/test_start_synthetic.py"
python3 "$VISION/tests/test_block_synthetic.py"
python3 "$VISION/tests/test_grasp_geom.py"
python3 "$VISION/tests/test_placement_geom.py"
python3 "$VISION/tests/test_obs_lines.py"

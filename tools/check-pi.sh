#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/pi4/motion"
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
python3 "$VISION/tests/test_stop_detect.py"
python3 "$VISION/tests/test_turntable.py"
# 检测器合成回归：盘/环/二维码/场地坐标换算
# （2026-12-09 补：这 6 套此前不在 CI 里，和 test_calib_intr 一样属于"红了没人知道"的风险面）
python3 "$VISION/tests/test_disk_synthetic.py"
python3 "$VISION/tests/test_ring_synthetic.py"
python3 "$VISION/tests/test_ring_ladder.py"
python3 "$VISION/tests/test_ring_radial.py"
python3 "$VISION/tests/test_qr_synthetic.py"
python3 "$VISION/tests/test_geo.py"
# 内参标定自检：合成图按已知内参渲染 -> 反推必须回到真值。
# 2026-12-09 前它从未进过 CI，红了两套环境没人发现（见 PR #43）。
python3 "$VISION/tests/test_calib_intr.py"
# 决策层：任务码解析 + 观测解析 + 抓取子状态机 + 主状态机 + 薄壳E2E（纯逻辑/localhost，不依赖相机）
python3 "$ROOT/pi4/decision/tests/test_task_code.py"
python3 "$ROOT/pi4/decision/tests/test_observations.py"
python3 "$ROOT/pi4/decision/tests/test_pick.py"
python3 "$ROOT/pi4/decision/tests/test_engine.py"
python3 "$ROOT/pi4/decision/tests/test_main.py"

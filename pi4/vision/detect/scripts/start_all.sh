#!/usr/bin/env bash
# start_all.sh —— 一键启动：先起 C++ 规划进程，再起视觉进程
#
# 用法:
#   bash scripts/start_all.sh                       # 台架：无串口，MODE=idle
#   SERIAL_DEV=/dev/ttyACM0 MODE=plan bash scripts/start_all.sh
#   PLANNER_BIN=~/pi4/build/vision_main bash scripts/start_all.sh
#
# 环境变量:
#   PLANNER_BIN  C++ 主程序（默认 ~/pi4/build/vision_main）
#   SERIAL_DEV   串口设备（默认 /dev/ttyACM0；台架可不存在，靠 MODE=idle 跑）
#   MODE         idle|manual|plan（默认 idle）
#   ROLE         视觉角色 top|rear（默认 top；端口取 config/cameras.yaml）
#   LOG_DIR      日志目录（默认 /tmp）
#
# 顺序说明:
#   C++ 侧 listen，Python 侧 connect 并 1s 重连 —— 所以先起 C++ 更稳，
#   但即便顺序反了也能自愈（这是 V4 决策"视觉崩了车照跑"的一部分）。
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE" || exit 1

PLANNER_BIN="${PLANNER_BIN:-$HOME/pi4/build/vision_main}"
SERIAL_DEV="${SERIAL_DEV:-/dev/ttyACM0}"
MODE="${MODE:-idle}"
LOG_DIR="${LOG_DIR:-/tmp}"

echo "== 1) 自检 =="
bash scripts/preflight.sh || exit 1

if [ ! -x "$PLANNER_BIN" ]; then
    echo "!! 找不到可执行的 C++ 主程序: $PLANNER_BIN"
    echo "   到 pi4/Path Planning 里 cmake -B build && cmake --build build -j4"
    exit 1
fi

echo
echo "== 2) 启动 C++ 规划进程（后台）=="
# 注意：vision_main 目前不认 --obs-port（未知参数会直接退出），观测监听随
# C++ 观测消费者一起加；这里先不传，避免一启动就挂。
"$PLANNER_BIN" --device "$SERIAL_DEV" --mode "$MODE" --time 86400 \
               > "$LOG_DIR/planner.log" 2>&1 &
PLANNER_PID=$!
echo "   pid=$PLANNER_PID  log=$LOG_DIR/planner.log"

cleanup() {
    echo
    echo "== 收尾：停 C++ =="
    kill "$PLANNER_PID" 2>/dev/null
    wait "$PLANNER_PID" 2>/dev/null
    exit 0
}
trap cleanup INT TERM

# 等 C++ 进程活过 1 s（端口监听还没有，只能看进程）
sleep 1
if ! kill -0 "$PLANNER_PID" 2>/dev/null; then
    echo "!! C++ 进程启动后立刻退出，看 $LOG_DIR/planner.log"
    exit 1
fi

echo
echo "== 3) 启动视觉进程（前台，Ctrl+C 结束全部）=="
ROLE="${ROLE:-top}" bash scripts/run_vision.sh 2>&1 | tee "$LOG_DIR/vision.log"

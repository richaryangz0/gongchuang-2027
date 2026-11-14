#!/usr/bin/env bash
# run_vision.sh —— 启动一路视觉进程（相机 -> 检测 -> 观测行）
#
# 用法:
#   bash scripts/run_vision.sh                  # 默认 ROLE=top（6000: disk/ring/block）
#   ROLE=rear bash scripts/run_vision.sh        # 6001: qr
#   ROLE=top SOURCE=disk bash scripts/run_vision.sh
#
# 环境变量:
#   ROLE      相机角色（config/cameras.yaml 里的 top/rear；默认 top）
#   SOURCE    覆盖角色的默认检测器（disk|ring|block|qr|all）；不设则用角色默认
#   OBS_PORT  覆盖端口（默认取配置里该角色的 port）
#   CONF_MIN  置信度下限（默认 0.35）
#   H_FILE    标定文件（默认 config/homography.yaml）
#
# 端口即角色：top=6000、rear=6001。C++ 侧两个监听端口尚未实现，见
# records/pi5-dual-camera-2026-11-14.md。
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE" || exit 1

ROLE="${ROLE:-top}"
SOURCE="${SOURCE:-}"
OBS_PORT="${OBS_PORT:-}"
CONF_MIN="${CONF_MIN:-0.35}"
H_FILE="${H_FILE:-config/homography.yaml}"

ARGS=(--camera "$ROLE" --h "$H_FILE" --conf-min "$CONF_MIN")
[ -n "$SOURCE" ] && ARGS+=(--source "$SOURCE")
[ -n "$OBS_PORT" ] && ARGS+=(--port "$OBS_PORT")

echo "[vision] role=$ROLE source=${SOURCE:-（角色默认）} port=${OBS_PORT:-（取配置）} h=$H_FILE"
# 关键：只用 exec，让 systemd 能正确接管进程与信号
exec python3 obs_client.py "${ARGS[@]}"

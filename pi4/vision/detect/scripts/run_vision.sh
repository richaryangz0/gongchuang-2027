#!/usr/bin/env bash
# run_vision.sh —— 只启动"视觉进程"（相机 + 检测 + 观测行）
#
# 用法:
#   bash scripts/run_vision.sh                 # 默认：全部检测器，连 127.0.0.1:6000
#   SOURCE=disk bash scripts/run_vision.sh     # 只跑圆盘（省 CPU）
#   OBS_PORT=6000 CAM_INDEX=0 bash scripts/run_vision.sh
#
# 环境变量:
#   OBS_PORT   观测端口（默认 6000，必须和 C++ 的 --obs-port 一致）
#   CAM_INDEX  相机编号（Pi 上 /dev/video0 = 0）
#   SOURCE     disk|ring|block|qr|all（默认 all）
#   CONF_MIN   置信度下限（默认 0.35）
#   H_FILE     标定文件（默认 config/homography.yaml）
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE" || exit 1

OBS_PORT="${OBS_PORT:-6000}"
CAM_INDEX="${CAM_INDEX:-0}"
SOURCE="${SOURCE:-all}"
CONF_MIN="${CONF_MIN:-0.35}"
H_FILE="${H_FILE:-config/homography.yaml}"

echo "[vision] start: index=$CAM_INDEX source=$SOURCE port=$OBS_PORT h=$H_FILE"
# 关键：只用 exec，让 systemd 能正确接管进程与信号
exec python3 obs_client.py \
    --host 127.0.0.1 --port "$OBS_PORT" \
    --index "$CAM_INDEX" --source "$SOURCE" \
    --h "$H_FILE" --conf-min "$CONF_MIN"

#!/usr/bin/env bash
# preflight.sh —— Pi 上跑视觉前的自检（缺什么直接说出来，别等跑起来才发现）
#
# 用法:  bash scripts/preflight.sh
# 退出码: 0 全过；1 有缺项
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE" || exit 1

fail=0
say() { printf '%-30s %s\n' "$1" "$2"; }

# 1) python + cv2 + numpy
if ! command -v python3 >/dev/null 2>&1; then
    say "python3" "缺失"
    exit 1
fi
ver="$(python3 -c 'import cv2,numpy;print(cv2.__version__, numpy.__version__)' 2>/dev/null)"
if [ -z "$ver" ]; then
    say "cv2 / numpy" "导入失败（apt install python3-opencv python3-numpy）"
    fail=1
else
    say "cv2 / numpy" "$ver"
    case "$ver" in
        4.5.*) : ;;
        5.*|4.[0-4].*) say "版本警告" "不是 4.5.4，行为可能与标定/测试不一致" ;;
    esac
fi

# 2) 相机
if [ -e /dev/video0 ]; then
    say "/dev/video0" "ok"
else
    say "/dev/video0" "缺失（lsusb 看相机，dmesg 看 uvcvideo）"
    fail=1
fi

# 3) 标定文件
if [ -f config/homography.yaml ]; then
    say "config/homography.yaml" "ok"
else
    say "config/homography.yaml" "缺失（先跑 calib_h.py）"
    fail=1
fi

# 4) 观测端口（默认 6000）
PORT="${OBS_PORT:-6000}"
if command -v ss >/dev/null 2>&1 && ss -ltn 2>/dev/null | grep -q ":$PORT "; then
    say "端口 $PORT" "已被占用（可能有旧进程，ss -ltnp）"
else
    say "端口 $PORT" "空闲"
fi

# 5) 磁盘
avail="$(df -m "$HERE" | awk 'NR==2{print $4}')"
if [ "${avail:-0}" -lt 500 ]; then
    say "剩余空间" "${avail} MB（偏低，录像会写满）"
else
    say "剩余空间" "${avail} MB"
fi

if [ "$fail" -ne 0 ]; then
    echo
    echo "有缺项，先修好再跑。"
    exit 1
fi
echo
echo "自检通过。"
exit 0

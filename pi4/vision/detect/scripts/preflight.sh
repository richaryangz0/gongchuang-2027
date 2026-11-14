#!/usr/bin/env bash
# preflight.sh —— Pi 上跑视觉前的自检（缺什么直接说出来，别等跑起来才发现）
#
# 用法:  bash scripts/preflight.sh [top|rear|both]
# 退出码: 0 全过；1 有缺项
#
# 2026-11-14 改：双相机。按角色跑 camera.py --check（设备 + 能否读到帧），
# 不再只看 /dev/video0 —— 两台相机时那一个节点说明不了任何事。
set -u

HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE" || exit 1

ROLE_ARG="${1:-both}"
case "$ROLE_ARG" in
    top|rear) ROLES="$ROLE_ARG" ;;
    both)     ROLES="top rear" ;;
    *)        echo "用法: bash scripts/preflight.sh [top|rear|both]"; exit 2 ;;
esac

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

# 2) 相机（按角色：设备存在 + 能打开 + 能读到帧）
for r in $ROLES; do
    if out="$(python3 camera.py --check --camera "$r" 2>&1)"; then
        say "camera:$r" "$(printf '%s' "$out" | tail -1)"
    else
        say "camera:$r" "打不开"
        printf '%s\n' "$out" | sed 's/^/    /'
        fail=1
    fi
done

# 3) 标定文件（H 必须有；内参可缺，缺了会走原始图）
if [ -f config/homography.yaml ]; then
    say "config/homography.yaml" "ok"
else
    say "config/homography.yaml" "缺失（先跑 calib_h.py）"
    fail=1
fi
if [ -f config/camera_intrinsics.yaml ]; then
    say "config/camera_intrinsics.yaml" "ok"
else
    say "config/camera_intrinsics.yaml" "缺失（不做去畸变；H 若要求去畸变会拒跑）"
fi

# 4) 观测端口（默认从 config/cameras.yaml 取）
PORTS="$(python3 - <<'PY' 2>/dev/null
import camera
for _role, item in sorted(camera.load_cameras().items()):
    p = item.get("port")
    if p:
        print("%s:%s" % (_role, p))
PY
)"
if [ -n "$PORTS" ]; then
    for item in $PORTS; do
        role="${item%%:*}"
        port="${item##*:}"
        if command -v ss >/dev/null 2>&1 && ss -ltn 2>/dev/null | grep -q ":$port "; then
            say "端口 $port ($role)" "已被占用（可能有旧进程，ss -ltnp）"
        else
            say "端口 $port ($role)" "空闲"
        fi
    done
else
    say "观测端口" "配置里没有 port（config/cameras.yaml）"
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

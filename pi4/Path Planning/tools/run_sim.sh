#!/usr/bin/env bash
# run_sim.sh —— 一键启动仿真三件套（sim_f407 + pc_viewer + vision_main）
#
# 用法:
#   ./tools/run_sim.sh [zone] [time] [vision_main 透传参数...]
#     zone: 1|2   出发区（默认 1）
#     time: 秒    主程序运行时长（默认 145，z1 16 点实测 ~141s 内到齐，见决策 #45/#46）；
#                 仅当第 2 参为纯数字才当作时长，否则整段透传给 vision_main
#     透传参数: --block x,y（可重复，M1.7 A* 避障注入）；--block random:N[:种子]（随机撒
#               N 个块，种子缺省随机、指定可复现，展开后打印坐标供 sweep_check 复放）
#               --stations 名1,名2（决策 #47 通用启动模式，如 coarse1,store1；
#               缺省 = 固定任务 raw,coarse2,store2）
#
# 行为:
#   1. 后台起 sim_f407（自建 pty，自动解析 PTY: /dev/pts/N）
#   2. 后台起 pc_viewer.py（PNG 写 build/viewer.png；有 eog 时顺带弹窗自动重载）
#   3. 前台跑 vision_main（日志直接滚屏，跑完自动退出）
#   4. 无论正常结束还是 Ctrl+C，trap 都会杀掉后台的 sim/viewer/eog —— 不留孤儿进程
#
# 日志: /tmp/run_sim.<PID>.{sim,viewer}.log   遥测: /tmp/z<zone>.ndjson + .csv
set -u

ZONE="${1:-1}"
shift
TIME="145"   # 决策 #46（0.2 对准，北退腿取消）后 z1 16 点 / z2 17 点；双块 A* 绕障场景最紧 ~141s，145 留余量（教训：加腿后实测全程时长，勿按腿数线性外推）
TIME_EXPLICIT=0
if [ "$#" -gt 0 ] && [[ "$1" =~ ^[0-9]+$ ]]; then   # 纯数字第 2 参 = 时长；否则全部透传
    TIME="$1"
    TIME_EXPLICIT=1
    shift
fi
EXTRA=("$@")
# d-T21（用户"随机块还没跑完进程就结束了"）：15 块绕行实测 >145s。vision_main 已改
# "任务完成即收尾"——上限只在块真封死原地保持时兜底，故带块时缺省上限放宽到 260s，
# 完成即提前退出、不多等；用户显式给的第 2 参仍然优先。
if [ "$TIME_EXPLICIT" = 0 ] && printf '%s\n' ${EXTRA[@]+"${EXTRA[@]}"} | grep -qx -- "--block"; then
    TIME=260
fi
PORT=9000
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

case "$ZONE" in
    1) POSE="0.14,2.40,1.5708" ;;
    2) POSE="0.14,0.28,1.5708" ;;
    *) echo "zone 只能是 1 或 2"; exit 1 ;;
esac

# 随机多块（决策 #49）：--block random:N[:种子] 交给 vision_main **骨架内展开**——
# 候选来自真实骨架腿（沿腿线 15 站位 × 侧偏 |d|≤0.15，全部落在"车半宽+块有效半边
# 0.18"以内 = 必挡直连），再用真 PathPlanner 逐腿验证：源腿必须产生绕障（size>1）、
# 其余所有腿必须可绕通（非空）；多块在累积块集上验证（贪心），避免并排夹死走廊。
# d-T20 用户实测教训：旧 Python"外围候选带"为防封死把路径附近全部排除，块落点离所有
# 骨架腿 ≥0.25m、A* 根本不用绕 = 测不到算法（用户："块都放在我不经过的路线上面"）；
# 另注：窄走廊（西廊自由带 24cm / 中轴 6cm / 南带 24cm）里块禁带 36cm 比走廊宽，只有
# 几 cm 宽的"挡路且绕得开"窗，采样必须够细（旧 2 档侧偏够不着）。
# 种子可复现；选中的坐标打印出来，离线 sweep_check 必须带同样的 --block 序列。
expand_random_blocks() {   # $1=random:N[:种子]，其余 $@ = vision_main 的其它参数（含 --stations/显式块）
    local spec="$1"; shift
    "$ROOT/build/vision_main" --mode plan --zone "$ZONE" --dump-blocks --block "$spec" "$@"
}

# 展开 EXTRA 里的 random 块为具体坐标（其余参数原样保留）
if [ "${#EXTRA[@]}" -gt 0 ]; then
    EXPANDED=()
    i=0
    while [ "$i" -lt "${#EXTRA[@]}" ]; do
        if [ "${EXTRA[$i]}" = "--block" ] && [ "$((i + 1))" -lt "${#EXTRA[@]}" ] \
           && [[ "${EXTRA[$((i + 1))]}" == random:* ]]; then
            SPEC="${EXTRA[$((i + 1))]}"
            RS="${SPEC#random:}"                      # N 或 N:种子
            RN="${RS%%:*}"
            if [[ "$RS" == *:* ]]; then SEED="${RS#*:}"; else SEED=$(( (RANDOM << 15) | RANDOM )); fi
            # 其余参数一并传给展开：候选依赖骨架序列（--stations）与既有显式块
            DUMP_ARGS=()
            j=0
            while [ "$j" -lt "${#EXTRA[@]}" ]; do
                if [ "$j" -ne "$i" ] && [ "$j" -ne "$((i + 1))" ]; then DUMP_ARGS+=("${EXTRA[$j]}"); fi
                j=$((j + 1))
            done
            echo "=== 随机块 random:$RN:$SEED → 骨架内展开（真规划器逐腿验证）==="
            RB=()
            while IFS= read -r c; do
                [ -z "$c" ] && continue
                # 防御过滤：dump 的 stdout 应该只有 "x,y" 块坐标行（%.2f 格式）。
                # d-T21 事故兜底：万一 stdout 再混进日志行（含逗号），不能被 atof
                # 静默解析成幻影块（如 "(0.14, 2.40" → (0,2.4) 封死发车角）。
                [[ "$c" =~ ^[0-9]+\.[0-9]+,[0-9]+\.[0-9]+$ ]] || { echo "    （跳过非坐标行：$c）"; continue; }
                echo "    --block $c"
                RB+=("--block" "$c")
            done < <(expand_random_blocks "random:$RN:$SEED" ${DUMP_ARGS[@]+"${DUMP_ARGS[@]}"})
            SWEEP_CMD="python3 tools/sweep_check.py /tmp/z${ZONE}.truth.csv config/map_field.yaml"
            for c in "${RB[@]}"; do [ "$c" = "--block" ] && continue; SWEEP_CMD+=" --block $c"; done
            echo "    离线核查命令：$SWEEP_CMD --png build/sweep_z${ZONE}.png"
            EXPANDED+=("${RB[@]}")
            i=$((i + 2))
        else
            EXPANDED+=("${EXTRA[$i]}")
            i=$((i + 1))
        fi
    done
    EXTRA=("${EXPANDED[@]}")
fi

# 防叠跑：清掉上一轮可能残留的同类进程（-x 精确名匹配，避免 pkill -f 误伤）
pkill -x sim_f407 2>/dev/null
pkill -f "tools/pc_viewer\.py" 2>/dev/null
sleep 0.3

LOG="/tmp/run_sim.$$."
TRUTH="/tmp/z$ZONE.truth.csv"
echo "=== 启动 sim_f407（pose=$POSE）==="
"$ROOT/build/sim_f407" --pose "$POSE" --truth-file "$TRUTH" > "${LOG}sim.log" 2>&1 &
SIM_PID=$!
sleep 1
PTY=$(grep -o '/dev/pts/[0-9]*' "${LOG}sim.log" | head -1)
if [ -z "$PTY" ]; then
    echo "错误：sim_f407 没打印 PTY，启动失败。日志："
    cat "${LOG}sim.log"
    kill "$SIM_PID" 2>/dev/null
    exit 1
fi
echo "    sim pid=$SIM_PID  虚拟串口=$PTY"

echo "=== 启动 pc_viewer（TCP $PORT → build/viewer.png）==="
# 只挑出 --block 对透传给 viewer（块要画进底图）；其余透传参数仅 vision_main 认识
VBLOCKS=()
i=0
while [ "$i" -lt "${#EXTRA[@]}" ]; do
    if [ "${EXTRA[$i]}" = "--block" ] && [ "$((i + 1))" -lt "${#EXTRA[@]}" ]; then
        VBLOCKS+=("--block" "${EXTRA[$((i + 1))]}")
        i=$((i + 2))
    else
        i=$((i + 1))
    fi
done
python3 "$ROOT/tools/pc_viewer.py" --port "$PORT" ${VBLOCKS[@]+"${VBLOCKS[@]}"} \
    > "${LOG}viewer.log" 2>&1 &
VIEWER_PID=$!
EOG_PID=""
if command -v eog >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    nohup eog "$ROOT/build/viewer.png" >/dev/null 2>&1 &
    EOG_PID=$!
    echo "    eog 弹窗中（关闭窗口不影响运行，PNG 每 0.2s 原子刷新）"
fi
echo "    viewer pid=$VIEWER_PID"

# —— 跑完杀进程的关键：EXIT trap 对正常退出 / Ctrl+C / 出错一律生效 ——
cleanup() {
    echo
    echo "=== 清理后台进程 ==="
    kill "$SIM_PID" "$VIEWER_PID" 2>/dev/null
    [ -n "$EOG_PID" ] && kill "$EOG_PID" 2>/dev/null
    sleep 0.3
    pgrep -x sim_f407 >/dev/null && { pkill -x sim_f407; echo "    强杀残留 sim_f407"; }
    echo "    完成（sim / viewer / eog 已停）"
}
trap cleanup EXIT INT TERM

echo "=== 启动 vision_main（zone=$ZONE time=${TIME}s，前台，Ctrl+C 可随时中断）==="
"$ROOT/build/vision_main" --device "$PTY" --mode plan --zone "$ZONE" --time "$TIME" \
    --tcp-port "$PORT" --telemetry "/tmp/z$ZONE.ndjson" --truth "$TRUTH" \
    ${EXTRA[@]+"${EXTRA[@]}"}   # 防护写法：空数组时整体消失，bash<4.4 的 set -u 也不报 unbound

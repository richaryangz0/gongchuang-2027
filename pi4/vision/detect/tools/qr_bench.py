#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""qr_bench.py -- 二维码批量实测：按目录/文件名分组统计成功率与耗时

用法:
    python3 tools/qr_bench.py --dir data/qr
    python3 tools/qr_bench.py --dir data/qr --expect 452+321+254+312 --out reports/qr.md
    python3 tools/qr_bench.py --dir data/qr --group-depth 2      # 用前两级目录分组

分组规则:
    默认用**文件名里第一个下划线之前的部分**分组，例如
        d200_a00_01.png  d200_a00_02.png  ->  组 "d200_a00"
    也可以用 --separator 改（如用 "-"）。
    目录结构按 <dir>/<组名>/xxx.png 放也可以（--group-depth 1）。

输出:
    每组：张数 / 成功数 / 成功率 / 耗时 mean+p95 / retry 等级分布
    额外：失败样本复制到 <dir>/failures/（便于回看）

为什么要分组:
    "二维码能不能读" 不是一个数，而是"200mm 时 100%、500mm 时 60%"——
    分组统计才能看出"车要开多近"。
"""
import argparse
import os
import shutil
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_qr  # noqa: E402

EXTS = (".png", ".jpg", ".jpeg", ".bmp")


def load(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def group_of(path, root, depth, sep):
    rel = os.path.relpath(path, root)
    parts = rel.replace("\\", "/").split("/")
    if depth > 0 and len(parts) > 1:
        return "/".join(parts[:depth])
    name = os.path.splitext(parts[-1])[0]
    return name.split(sep)[0] if sep in name else name


def pct(v, q):
    return float(np.percentile(v, q)) if v else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True, help="图片目录")
    ap.add_argument("--expect", default=None, help="正确内容（不给则只判断'解出非空'）")
    ap.add_argument("--group-depth", type=int, default=0, help="用前 N 级目录分组（0=按文件名）")
    ap.add_argument("--separator", default="_", help="文件名分组分隔符，默认 _")
    ap.add_argument("--out", default=None, help="Markdown 报告路径")
    ap.add_argument("--no-failures", action="store_true", help="不复制失败样本")
    args = ap.parse_args()

    if not os.path.isdir(args.dir):
        print("目录不存在: %s" % args.dir)
        return 1

    files = []
    for dp, _, fns in os.walk(args.dir):
        for fn in sorted(fns):
            if fn.lower().endswith(EXTS):
                files.append(os.path.join(dp, fn))
    files.sort()
    if not files:
        print("目录里没有图片: %s" % args.dir)
        return 1

    groups = {}
    for f in files:
        g = group_of(f, args.dir, args.group_depth, args.separator)
        groups.setdefault(g, []).append(f)

    fail_dir = os.path.join(args.dir, "failures")
    if not args.no_failures:
        os.makedirs(fail_dir, exist_ok=True)

    print("=== QR bench ===")
    print("dir: %s   图片 %d 张   组 %d 个   expect=%r\n" % (args.dir, len(files), len(groups), args.expect))
    head = "%-16s %5s %5s %7s %12s %14s" % ("group", "n", "ok", "rate", "ms mean/p95", "retry 0/1/2/fail")
    print(head)
    print("-" * len(head))

    rows = []
    tot_n = tot_ok = 0
    all_ms = []
    for g in sorted(groups):
        n = ok = 0
        ms_list, retry_cnt, wrong = [], [0, 0, 0, 0], 0
        for f in groups[g]:
            img = load(f)
            if img is None:
                continue
            text, pts, ms, lvl = detect_qr.decode_qr(img, retry=True)
            n += 1
            ms_list.append(ms)
            all_ms.append(ms)
            good = (text == args.expect) if args.expect else bool(text)
            if good:
                ok += 1
                retry_cnt[max(lvl, 0)] += 1
            else:
                retry_cnt[3] += 1
                wrong += 1
                if not args.no_failures:
                    dst = os.path.join(fail_dir, "%s__%s.png" % (g.replace("/", "_"),
                                                                 os.path.splitext(os.path.basename(f))[0]))
                    try:
                        shutil.copyfile(f, dst)
                    except OSError:
                        pass
        tot_n += n
        tot_ok += ok
        rate = 100.0 * ok / n if n else 0.0
        rows.append((g, n, ok, rate, float(np.mean(ms_list)) if ms_list else 0.0,
                     pct(ms_list, 95), retry_cnt))
        print("%-16s %5d %5d %6.1f%% %12s %14s" % (
            g, n, ok, rate,
            "%.0f / %.0f" % (np.mean(ms_list), pct(ms_list, 95)) if ms_list else "-",
            "%d/%d/%d/%d" % tuple(retry_cnt)))

    print("-" * len(head))
    print("%-16s %5d %5d %6.1f%% %12s" % ("TOTAL", tot_n, tot_ok,
                                          100.0 * tot_ok / tot_n if tot_n else 0.0,
                                          "%.0f / %.0f" % (np.mean(all_ms), pct(all_ms, 95)) if all_ms else "-"))
    if args.expect:
        print("\n注: 成功率按「文本完全等于 expect」计；不相等会计入失败并复制到 %s" % fail_dir)
    else:
        print("\n注: 未给 --expect，只判断「解出非空」。要验正确性请传 --expect。")

    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            f.write("# QR bench · %s\n\n" % time.strftime("%Y-%m-%d %H:%M"))
            f.write("- 目录: `%s`\n- expect: `%s`\n- 图片: %d 张 / %d 组\n\n"
                    % (args.dir, args.expect, tot_n, len(groups)))
            f.write("| group | n | ok | rate | ms mean/p95 | retry 0/1/2/fail |\n")
            f.write("|---|---|---|---|---|---|\n")
            for (g, n, ok, rate, m, p95, rc) in rows:
                f.write("| %s | %d | %d | %.1f%% | %.0f / %.0f | %d/%d/%d/%d |\n"
                        % (g, n, ok, rate, m, p95, *rc))
            f.write("\n累计: %d/%d = %.1f%%\n" % (tot_ok, tot_n, 100.0 * tot_ok / max(tot_n, 1)))
        print("报告: %s" % args.out)
    return 0 if tot_ok == tot_n else 1


if __name__ == "__main__":
    sys.exit(main())

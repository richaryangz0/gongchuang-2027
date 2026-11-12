#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""eval_offline.py -- 离线评测：图片集 -> 检测率 / 中心误差 / 半径误差 / 耗时 / 失败样本

用法:
    python3 eval_offline.py --cases cases/synth/cases.json
    python3 eval_offline.py --cases cases/synth/cases.json --out reports/eval.md
    python3 eval_offline.py --cases x.json --tol-mm 8 --failures failures/

case 文件（JSON，避免依赖 PyYAML）:
{
  "h": "config/homography.yaml",          // 可选，缺省用命令行 --h
  "cases": [
    {"name":"ring6", "kind":"ring",  "image":"cases/synth/ring6.png",
     "expect":[{"idx":1,"x":200.0,"y":100.0,"r":20.0}, ...]},
    {"name":"blk6",  "kind":"block", "image":"...",
     "expect":[{"cid":1,"x":60.0,"y":120.0}, ...]},
    {"name":"qr1",   "kind":"qr",    "image":"...", "expect_text":"452+321+254+312"},
    {"name":"disk1", "kind":"disk",  "image":"...", "expect":[{"x":200.0,"y":100.0,"r":60.0}]}
  ]
}

指标口径:
    检出率 = 匹配上的目标 / 应检目标
    漏检   = 应有但没匹配上          （每例存一张标注图到 failures/）
    误检   = 报了但真值里没有
    中心误差 = 匹配对上后 |预测-真值| 的欧氏距离（mm），报均值与 p95
    耗时   = 单帧检测耗时 ms，报 p50 与 p95
"""
import argparse
import json
import os
import sys
import time
from datetime import datetime

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import geo  # noqa: E402

DEFAULT_TOL_MM = 15.0     # 匹配半径：超过就当没匹配上（防止"错配"给出虚假小误差）


def _imread(path):
    img = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit("读不到图片: %s" % path)
    return img


def _detect(kind, img, meta, tol):
    """返回 (detections, annotate_fn)。detection = dict(key,x,y,r,conf,label)"""
    if kind == "ring":
        import detect_ring
        rs = detect_ring.detect_rings(img, meta)
        dets = [dict(key=r.idx, x=r.cx_mm, y=r.cy_mm, r=r.r_mm, conf=r.conf, label="#%d" % r.idx)
                for r in rs]
        return dets, (lambda im: detect_ring.annotate(im, rs))
    if kind == "block":
        import detect_block
        bs = detect_block.detect_blocks(img, meta)
        dets = [dict(key=b.cid, x=b.cx_mm, y=b.cy_mm, r=0.0, conf=b.conf, label="%d:%s" % (b.cid, b.name))
                for b in bs]
        return dets, (lambda im: detect_block.annotate(im, bs))
    if kind == "disk":
        import detect_disk
        d = detect_disk.detect_disk(img, meta)
        if d is None:
            return [], (lambda im: im.copy())
        dets = [dict(key=1, x=d.cx_mm, y=d.cy_mm, r=d.r_mm, conf=d.conf, label="disk")]
        return dets, (lambda im: detect_disk.annotate(im, d))
    if kind == "qr":
        import detect_qr
        q = detect_qr.detect_qr(img, meta)
        if q is None:
            return [], (lambda im: im.copy())
        dets = [dict(key=1, x=q.cx_mm, y=q.cy_mm, r=0.0, conf=q.conf, label=q.text[:16], text=q.text)]
        return dets, (lambda im: detect_qr.annotate(im, q))
    raise SystemExit("未知 kind: %s" % kind)


def _match(expects, dets, tol):
    """先按 key 精确配，再按距离配。返回 (pairs, missed, false)。pairs = [(e,d)]"""
    pairs, used = [], set()
    # 1) key 相同
    for i, e in enumerate(expects):
        ek = e.get("key")
        if ek is None:
            continue
        for j, d in enumerate(dets):
            if j in used:
                continue
            if d.get("key") == ek:
                pairs.append((i, j))
                used.add(j)
                break
    # 2) 剩下的按最近距离
    for i, e in enumerate(expects):
        if any(p[0] == i for p in pairs):
            continue
        best, bestd = -1, tol
        for j, d in enumerate(dets):
            if j in used:
                continue
            dist = float(np.hypot(d["x"] - e["x"], d["y"] - e["y"]))
            if dist < bestd:
                best, bestd = j, dist
        if best >= 0:
            pairs.append((i, best))
            used.add(best)
    missed = [i for i in range(len(expects)) if not any(p[0] == i for p in pairs)]
    false = [j for j in range(len(dets)) if j not in used]
    return pairs, missed, false


def _pct(values, q):
    return float(np.percentile(values, q)) if values else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", required=True, help="case JSON 文件")
    ap.add_argument("--h", default=os.path.join(HERE, "config", "homography.yaml"))
    ap.add_argument("--out", default=None, help="Markdown 报告路径")
    ap.add_argument("--failures", default=None, help="失败样本目录（漏检/误检/超差）")
    ap.add_argument("--tol-mm", type=float, default=DEFAULT_TOL_MM)
    ap.add_argument("--conf-min", type=float, default=0.0, help="低于该置信度的检测视为无效")
    args = ap.parse_args()

    with open(args.cases, "r", encoding="utf-8") as f:
        spec = json.load(f)
    hpath = spec.get("h") or args.h
    if "H" in spec:                      # 合成用例自带假单应（不等同真实标定）
        meta = {"H": np.array(spec["H"], np.float64),
                "resolution": spec.get("resolution", [1280, 720])}
        hpath = "inline(合成)"
    else:
        if not os.path.isabs(hpath):
            hpath = os.path.join(HERE, hpath)
        meta = geo.load_homography(hpath)

    base = os.path.dirname(os.path.abspath(args.cases))
    if args.failures:
        os.makedirs(args.failures, exist_ok=True)

    stats = {}       # kind -> dict
    rows = []
    for case in spec["cases"]:
        kind = case["kind"]
        img_path = case["image"]
        if not os.path.isabs(img_path):
            img_path = os.path.join(base, img_path)
        img = _imread(img_path)

        expects = []
        if kind == "qr":
            if case.get("expect_text"):
                expects = [dict(key=1, x=0.0, y=0.0, r=0.0)]
        else:
            for e in case.get("expect", []):
                expects.append(dict(key=e.get("idx", e.get("cid", 1)),
                                    x=float(e["x"]), y=float(e["y"]), r=float(e.get("r", 0.0))))

        t0 = time.perf_counter()
        dets, ann = _detect(kind, img, meta, args.tol_mm)
        ms = (time.perf_counter() - t0) * 1000.0
        if args.conf_min > 0:
            dets = [d for d in dets if d["conf"] >= args.conf_min]

        # QR 单独按文本判定
        if kind == "qr":
            want = case.get("expect_text")
            got = dets[0].get("text") if dets else None
            ok = (want is None and got is None) or (want is not None and got == want)
            s = stats.setdefault("qr", dict(n=0, exp=0, det=0, tp=0, fn=0, fp=0, errs=[], rerrs=[], ms=[]))
            s["n"] += 1
            s["ms"].append(ms)
            if want:
                s["exp"] += 1
            if got:
                s["det"] += 1
            if ok and want:
                s["tp"] += 1
            elif want and not ok:
                s["fn"] += 1
            elif not want and got:
                s["fp"] += 1
            rows.append(dict(kind="qr", name=case["name"], exp=1 if want else 0,
                             det=1 if got else 0, ms=ms,
                             detail="%r -> %r" % (want, got), ok=ok))
            if not ok and args.failures:
                p = os.path.join(args.failures, "qr_%s.png" % case["name"])
                cv2.imencode(".png", ann(img))[1].tofile(p)
            continue

        pairs, missed, false = _match(expects, dets, args.tol_mm)
        errs, rerrs = [], []
        for (i, j) in pairs:
            e, d = expects[i], dets[j]
            errs.append(float(np.hypot(d["x"] - e["x"], d["y"] - e["y"])))
            if e["r"] > 0 and d["r"] > 0:
                rerrs.append(abs(d["r"] - e["r"]) / e["r"])

        s = stats.setdefault(kind, dict(n=0, exp=0, det=0, tp=0, fn=0, fp=0,
                                        errs=[], rerrs=[], ms=[]))
        s["n"] += 1
        s["exp"] += len(expects)
        s["det"] += len(dets)
        s["tp"] += len(pairs)
        s["fn"] += len(missed)
        s["fp"] += len(false)
        s["errs"].extend(errs)
        s["rerrs"].extend(rerrs)
        s["ms"].append(ms)

        bad = len(missed) or len(false) or any(e > args.tol_mm for e in errs)
        rows.append(dict(kind=kind, name=case["name"], exp=len(expects), det=len(dets),
                         tp=len(pairs), fn=len(missed), fp=len(false), ms=ms,
                         err=float(np.mean(errs)) if errs else float("nan"), ok=not bad))
        if bad and args.failures:
            p = os.path.join(args.failures, "%s_%s.png" % (kind, case["name"]))
            cv2.imencode(".png", ann(img))[1].tofile(p)

    # ---------------- 输出 ----------------
    summary = []
    for kind in ("ring", "block", "qr", "disk"):
        s = stats.get(kind)
        if not s:
            continue
        rate = (s["tp"] / s["exp"] * 100.0) if s["exp"] else float("nan")
        summary.append(dict(
            kind=kind, n=s["n"], exp=s["exp"], det=s["det"],
            fn=s["fn"], fp=s["fp"],
            rate=("%.1f%%" % rate) if s["exp"] else "-",
            err_mean=float(np.mean(s["errs"])) if s["errs"] else float("nan"),
            err_p95=_pct(s["errs"], 95),
            rerr=float(np.mean(s["rerrs"])) * 100.0 if s["rerrs"] else float("nan"),
            ms50=_pct(s["ms"], 50), ms95=_pct(s["ms"], 95)))

    head = "%-7s %5s %6s %6s %5s %5s %7s %13s %9s %13s" % (
        "kind", "cases", "target", "found", "miss", "false", "rate", "err mean/p95", "r_err", "ms p50/p95")
    print("=== eval_offline %s ===" % datetime.now().strftime("%Y-%m-%d %H:%M"))
    print("cases: %s   homography: %s   tol=%.1f mm" % (args.cases, hpath, args.tol_mm))
    print("")
    print(head)
    print("-" * len(head))
    for r in summary:
        print("%-7s %5d %6d %6d %5d %5d %7s %13s %9s %13s" % (
            r["kind"], r["n"], r["exp"], r["det"], r["fn"], r["fp"], r["rate"],
            ("%.2f / %.2f mm" % (r["err_mean"], r["err_p95"])) if r["exp"] and not np.isnan(r["err_mean"]) else "-",
            ("%.2f %%" % r["rerr"]) if not np.isnan(r["rerr"]) else "-",
            "%.0f / %.0f ms" % (r["ms50"], r["ms95"])))
    print("")
    print("逐例:")
    for r in rows:
        print("  [%s] %-7s %-14s 期望%2d 检出%2d  %5.0fms %s" % (
            "OK " if r["ok"] else "BAD", r["kind"], r["name"], r["exp"], r["det"],
            r["ms"], r.get("detail", "")))
    print("")
    print("注: 颜色编号 1红 2黄 3蓝 4绿 5黑 6浅蓝；错配会体现在 miss/false 列。")
    print("注: QR 的 err 列无意义（只要文本对）；p95 在样本少时等于最大值。")

    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        md = ["# 离线评测 · %s" % datetime.now().strftime("%Y-%m-%d %H:%M"), "",
              "- 用例集: `%s`" % args.cases,
              "- 单应: `%s`" % hpath,
              "- 匹配半径: %.1f mm（超过即视为未匹配）" % args.tol_mm, "",
              "| kind | 用例 | 目标 | 检出 | 漏检 | 误检 | 检出率 | 中心误差 均值/p95 | 半径误差 | 耗时 p50/p95 |",
              "|---|---|---|---|---|---|---|---|---|---|"]
        for r in summary:
            md.append("| %s | %d | %d | %d | %d | %d | %s | %s | %s | %.0f / %.0f ms |" % (
                r["kind"], r["n"], r["exp"], r["det"], r["fn"], r["fp"], r["rate"],
                ("%.2f / %.2f mm" % (r["err_mean"], r["err_p95"])) if r["exp"] and not np.isnan(r["err_mean"]) else "-",
                ("%.2f %%" % r["rerr"]) if not np.isnan(r["rerr"]) else "-",
                r["ms50"], r["ms95"]))
        md += ["", "## 逐例", ""]
        for r in rows:
            md.append("- `%s` %s %s: 期望%d 检出%d %.0fms %s" % (
                "OK" if r["ok"] else "BAD", r["kind"], r["name"], r["exp"], r["det"],
                r["ms"], r.get("detail", "")))
        md += ["", "## 口径", "",
               "- 检出率 = 匹配上的目标 / 应检目标；漏检 = 应有未报；误检 = 报了但没有",
               "- 中心误差：匹配后 |预测-真值| 的欧氏距离（mm），报均值与 p95",
               "- 耗时：单帧检测耗时；p95 才是掉帧风险（30fps 预算 33ms）",
               "- 合成用例的 H 是「假单应」（写在 cases.json 里），mm 数值只用于自洽性，不代表真实工位精度",
               ""]
        with open(args.out, "w", encoding="utf-8") as f:
            f.write("\n".join(md))
        print("\n报告已写入 %s" % args.out)

    bad = any(not r["ok"] for r in rows)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
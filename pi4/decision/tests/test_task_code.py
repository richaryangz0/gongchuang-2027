#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_task_code.py -- 任务码解析的单测（纯 Python，不需要相机/图片）

跑法: python3 tests/test_task_code.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import task_code as tc

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def expect_error(name, text):
    parsed, err = tc.try_parse_task_code(text)
    check(name, parsed is None and err, "-> %r" % err)


def main():
    t = tc.parse_task_code("452+321+254+312")
    check("4 组数", t["batch1_colors"] == [4, 5, 2] and t["batch1_pos"] == [3, 2, 1]
          and t["batch2_colors"] == [2, 5, 4] and t["batch2_pos"] == [3, 1, 2], t)
    check("canonical 还原", tc.canonical(t) == "452+321+254+312")
    check("describe 含颜色名", "绿" in tc.describe(t) and "浅蓝" not in tc.describe(t))

    t2 = tc.parse_task_code("  452 + 321 + 254 + 312 \n")
    check("容忍空格/换行", tc.canonical(t2) == "452+321+254+312")

    t3 = tc.parse_task_code("666+111+222+333")
    check("全 6/全 1 合法", t3["batch1_colors"] == [6, 6, 6])

    expect_error("只有 3 组", "452+321+254")
    expect_error("有 5 组", "452+321+254+312+111")
    expect_error("某组 2 位", "45+321+254+312")
    expect_error("某组 4 位", "4521+321+254+312")
    expect_error("含 0", "402+321+254+312")
    expect_error("含 7", "472+321+254+312")
    expect_error("含字母", "45a+321+254+312")
    expect_error("空串", "")
    expect_error("None", None)
    expect_error("缺 + 号", "452321254312")

    # 原有二维码测试图里的码就是 452+321+254+312，确认与 detect_qr 的约定一致
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())

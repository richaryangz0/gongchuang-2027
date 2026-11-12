#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task_code.py -- 二维码任务码解析（"452+321+254+312" -> 4 组）

依据: 视觉学习指南_智能搬运_2027.md 附录 A（任务码解析）与 §1.1 规则表:
    4 组三位数，每组 3 位，每位是颜色编号 1红 2黄 3蓝 4绿 5黑 6浅蓝
    第 1 组 batch1_colors = 第一批三个物料的颜色（按放置顺序）
    第 2 组 batch1_pos    = 第一批三个物料的放置位置
    第 3 组 batch2_colors = 第二批颜色
    第 4 组 batch2_pos    = 第二批放置位置

为什么单独一个文件:
    detect_qr 只负责"把码读出来"，读到的是字符串；
    真正要用的是 4 组数（顺序、颜色、位置），所以解析必须是一个独立、可单测的纯函数，
    不依赖 cv2，C++ 那边或显示节点也能复用同样的规则。

用法:
    from task_code import parse_task_code, try_parse_task_code, describe
    t = parse_task_code("452+321+254+312")
    t["batch1_colors"]      # [4, 5, 2]
    t["batch1_pos"]         # [3, 2, 1]
    ok, t, err = try_parse_task_code(text)   # 不抛异常的版本，适合实时循环
"""
COLOR_NAMES = {1: "red", 2: "yellow", 3: "blue", 4: "green", 5: "black", 6: "lblue"}
COLOR_NAMES_CN = {1: "红", 2: "黄", 3: "蓝", 4: "绿", 5: "黑", 6: "浅蓝"}

GROUPS = ("batch1_colors", "batch1_pos", "batch2_colors", "batch2_pos")
GROUP_LABELS = {
    "batch1_colors": "第一批 颜色",
    "batch1_pos": "第一批 位置",
    "batch2_colors": "第二批 颜色",
    "batch2_pos": "第二批 位置",
}


class TaskCodeError(ValueError):
    """任务码格式不合法。"""


def parse_task_code(text):
    """解析任务码，返回 dict；格式不对抛 TaskCodeError（带原因）。"""
    if text is None:
        raise TaskCodeError("空字符串")
    s = "".join(str(text).split())          # 容忍空格/换行/制表符
    if not s:
        raise TaskCodeError("空字符串")
    parts = s.split("+")
    if len(parts) != 4:
        raise TaskCodeError("需要 4 组、用 + 分隔，实际 %d 组: %r" % (len(parts), s))
    groups = []
    for i, p in enumerate(parts):
        if len(p) != 3:
            raise TaskCodeError("第 %d 组应为 3 位，实际 %d 位: %r" % (i + 1, len(p), p))
        bad = [c for c in p if c not in "123456"]
        if bad:
            raise TaskCodeError("第 %d 组含非法字符 %r（只允许 1~6）" % (i + 1, "".join(bad)))
        groups.append([int(c) for c in p])
    out = {"raw": s}
    out.update(zip(GROUPS, groups))
    return out


def try_parse_task_code(text):
    """不抛异常的版本：返回 (parsed, error)。解析成功时 error 为 None。"""
    try:
        return parse_task_code(text), None
    except TaskCodeError as e:
        return None, str(e)


def canonical(parsed):
    """还原成规范写法 "452+321+254+312"。"""
    return "+".join("".join(str(d) for d in parsed[g]) for g in GROUPS)


def describe(parsed, cn=True):
    """人读的多行描述；cn=False 时用英文颜色名（终端编码不稳时更安全）。"""
    names = COLOR_NAMES_CN if cn else COLOR_NAMES
    lines = []
    for g in ("batch1_colors", "batch2_colors"):
        lines.append("%s: %s" % (GROUP_LABELS[g],
                                 " ".join(names[d] for d in parsed[g])))
    for g in ("batch1_pos", "batch2_pos"):
        lines.append("%s: %s" % (GROUP_LABELS[g],
                                 " ".join(str(d) for d in parsed[g])))
    return "\n".join(lines)

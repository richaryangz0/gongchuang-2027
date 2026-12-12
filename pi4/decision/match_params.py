#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""match_params.py -- 决策层比赛参数（match_params.yaml 的唯一加载入口）

现场约束（docs/当前技术基线.md）：路径写死 + 配置文件参数，现场只改配置、
不重编译、不改代码。所以启停区、各工位锚点坐标、各等待超时都从这里读。

坐标约定（docs/接口契约.md）：世界系，x 向右(场地右下角原点)、y 向上、
θ=0 沿 x+ 正角朝 y+，距离 m、角度 rad。锚点坐标待现场量场地后回填，默认 0 只是占位。
"""
from dataclasses import dataclass, field
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_YAML = os.path.join(HERE, "config", "match_params.yaml")


@dataclass
class Pose:
    """一个目标位姿（世界系）。"""
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    @classmethod
    def from_dict(cls, d):
        d = d or {}
        return cls(float(d.get("x", 0.0)), float(d.get("y", 0.0)),
                   float(d.get("theta", 0.0)))


@dataclass
class MatchParams:
    """决策层比赛参数。字段说明见 config/match_params.yaml 内的注释。"""
    start_zone: int = 1
    anchors: dict = field(default_factory=dict)    # name(str) -> Pose
    timeouts: dict = field(default_factory=dict)   # name(str) -> float(秒)
    action_durations: dict = field(default_factory=dict)  # name(str) -> float(秒)

    def anchor(self, name):
        """取某工位锚点位姿；缺省返回原点（占位，待现场量出后配置）。"""
        return self.anchors.get(name, Pose())

    def timeout(self, name, default):
        """取某等待超时（秒）；缺省返回 default。"""
        return float(self.timeouts.get(name, default))

    def duration(self, name, default):
        """取某动作时长（秒）；缺省返回 default。

        动作时长驱动抓取/放置节拍（Issue #62）：无抓稳/放稳传感器，固定时长
        即视为动作完成。全部参数**待实测**回填；仿真器使用同一套参数。
        """
        return float(self.action_durations.get(name, default))


def load(path=DEFAULT_YAML):
    """从 yaml 加载比赛参数。缺字段用默认值兜底，不抛异常（骨架阶段容忍占位）。"""
    import yaml
    data = {}
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    anchors = {k: Pose.from_dict(v) for k, v in (data.get("anchors") or {}).items()}
    return MatchParams(
        start_zone=int(data.get("start_zone", 1)),
        anchors=anchors,
        timeouts=dict(data.get("timeouts") or {}),
        action_durations=dict(data.get("action_durations") or {}),
    )

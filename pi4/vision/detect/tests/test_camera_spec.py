#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_camera_spec.py -- 相机设备解析/配置的纯逻辑测试（不需要相机）

覆盖 2026-11-14 双相机改造里最容易静默出错的部分：
    * 角色 -> 设备/端口的解析优先级（device > role > index）
    * config/cameras.yaml 的一层嵌套能否正确读回（自带 yaml 子集解析）
    * Linux 上"角色配了 by-id 但设备不存在"必须硬停，不能退回编号瞎猜
    * 仓库里那份 cameras.yaml 的角色/端口是否齐全

用法: python3 tests/test_camera_spec.py
输出 PASS/FAIL，全过返回 0。
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import geo      # noqa: E402
import camera   # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print("[%s] %-34s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)
    return cond


def expect_exit(name, fn, needle=""):
    """fn 必须抛 SystemExit，且消息里带 needle。"""
    try:
        fn()
    except SystemExit as exc:
        msg = str(exc)
        return check(name, needle in msg, msg.splitlines()[0][:80])
    except Exception as exc:                       # noqa: BLE001
        return check(name, False, "抛了 %s 而不是 SystemExit" % type(exc).__name__)
    return check(name, False, "没有抛异常")


def write(path, text):
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def main():
    # ---- 1. 参数 -> spec
    check("parse_device_index", camera.parse_device("0") == 0, repr(camera.parse_device("0")))
    check("parse_device_path",
          camera.parse_device("/dev/v4l/by-id/usb-x-video-index0")
          == "/dev/v4l/by-id/usb-x-video-index0")
    check("parse_device_empty", camera.parse_device("") is None)
    check("is_device_path_true", camera.is_device_path("/dev/v4l/by-id/x"))
    check("is_device_path_false", not camera.is_device_path(3))

    # ---- 2. 一层嵌套的 yaml 子集
    with tempfile.TemporaryDirectory() as tmp:
        cfg = os.path.join(tmp, "cameras.yaml")
        write(cfg, "\n".join([
            "# 注释不算",
            "top:",
            "  device: /dev/v4l/by-id/usb-top-video-index0",
            "  index_win: 1",
            "  port: 6000",
            "  width: 1280",
            "rear:",
            "  device: /dev/v4l/by-id/usb-rear-video-index0",
            "  port: 6001",
            "",
        ]))
        conf = camera.load_cameras(cfg)
        check("read_config_roles", sorted(conf) == ["rear", "top"], str(sorted(conf)))
        check("read_config_values", conf["top"]["port"] == 6000 and conf["top"]["index_win"] == 1,
              "%r" % (conf["top"],))
        check("read_config_str", conf["rear"]["device"].endswith("usb-rear-video-index0"))

        # 角色 -> 设备/端口：先造一个"存在的设备"，Linux 才不会在 resolve 里硬停
        fake_dev = os.path.join(tmp, "video-index0")
        write(fake_dev, "")
        conf_ok = {"top": {"device": fake_dev, "index_win": 1, "port": 6000}}
        spec, meta = camera.resolve(role="top", conf=conf_ok, verbose=False)
        check("resolve_role_meta", meta.get("port") == 6000, "%r" % (meta.get("port"),))
        if camera.platform_name() == "linux":
            check("resolve_role_device_path", spec == fake_dev, repr(spec))
        else:
            check("resolve_role_windows_index", spec == 1, repr(spec))

        # 设备不存在：Linux 必须硬停（不能静默退回编号）；Windows 走 index_win，不查路径
        conf_bad = {"top": {"device": "/dev/v4l/by-id/does-not-exist", "index_win": 1,
                            "port": 6000}}
        if camera.platform_name() == "linux":
            expect_exit("resolve_role_missing_device",
                        lambda: camera.resolve(role="top", conf=conf_bad, verbose=False),
                        "设备不存在")
        else:
            spec_bad, _ = camera.resolve(role="top", conf=conf_bad, verbose=False)
            check("resolve_role_windows_ignores_path", spec_bad == 1, repr(spec_bad))

        # 编号兜底（Linux 会告警，但仍是合法返回值）
        conf_idx = {"cam": {"index": 2, "index_win": 3, "port": 6100}}
        spec4, meta4 = camera.resolve(role="cam", conf=conf_idx, verbose=False)
        check("resolve_role_port_passthrough", meta4.get("port") == 6100)
        check("resolve_role_index_fallback",
              spec4 == (3 if camera.platform_name() == "windows" else 2), repr(spec4))

        # device 显式优先于 role/index
        spec3, _ = camera.resolve(role="cam", device="7", index=2, conf=conf_idx, verbose=False)
        check("resolve_device_priority", spec3 == 7, repr(spec3))

        # 未知角色
        expect_exit("resolve_unknown_role",
                    lambda: camera.resolve(role="nope", conf=conf, verbose=False),
                    "没有角色")

        # 什么都没给
        expect_exit("resolve_nothing",
                    lambda: camera.resolve(conf=conf, verbose=False), "没给")

    # ---- 3. 后端选择
    want = camera.cv2.CAP_DSHOW if camera.platform_name() == "windows" else camera.cv2.CAP_V4L2
    check("backend_first", camera.backend_candidates()[0] == want,
          "platform=%s" % camera.platform_name())

    # ---- 4. 仓库里那份配置必须齐全（防止改配置时漏角色/端口）
    shipped = camera.load_cameras()
    check("shipped_roles", {"top", "rear"} <= set(shipped), str(sorted(shipped)))
    check("shipped_ports",
          shipped.get("top", {}).get("port") == 6000 and shipped.get("rear", {}).get("port") == 6001,
          "top=%r rear=%r" % (shipped.get("top", {}).get("port"),
                              shipped.get("rear", {}).get("port")))
    check("shipped_devices_are_byid",
          all(str(shipped.get(r, {}).get("device", "")).startswith("/dev/v4l/by-id/")
              for r in ("top", "rear")))

    # ---- 5. 角色默认检测器覆盖 --source 的可选值
    import obs_client
    sources_ok = {"disk", "ring", "block", "qr", "grasp", "turntable", "grasp_ok", "all"}
    check("role_sources_subset",
          set(obs_client.ROLE_SOURCES) == {"top", "rear"}
          and all(set(v) <= sources_ok for v in obs_client.ROLE_SOURCES.values()),
          "%r" % (obs_client.ROLE_SOURCES,))

    # ---- 6. 模拟 Linux 分支：本地 Windows 也要能验证"设备不存在就硬停"
    real_platform = camera.platform_name
    try:
        camera.platform_name = lambda: "linux"
        with tempfile.TemporaryDirectory() as tmp:
            dev = os.path.join(tmp, "video0")
            write(dev, "")
            spec, _ = camera.resolve(role="x", conf={"x": {"device": dev}}, verbose=False)
            check("linux_role_uses_device", spec == dev, repr(spec))
            expect_exit("linux_missing_device_stops",
                        lambda: camera.resolve(role="x",
                                               conf={"x": {"device": "/dev/v4l/by-id/none"}},
                                               verbose=False),
                        "设备不存在")
            spec2, _ = camera.resolve(role="x", conf={"x": {"index": 2}}, verbose=False)
            check("linux_index_fallback_ok", spec2 == 2, repr(spec2))
    finally:
        camera.platform_name = real_platform

    # ---- 7. grasp_ok 的全部门限都能从命令行给（真机回填只改参数，不改代码）
    cli = obs_client.build_parser().parse_args([])
    check("cli_verify_knobs",
          (cli.verify_base_frames, cli.verify_shrink, cli.verify_track_px,
           cli.verify_miss_tol, cli.verify_recent_frames, cli.verify_occlusion_tol)
          == (5, 0.6, 40.0, 2, 3, 0.0),
          "base=%r shrink=%r track=%r miss=%r recent=%r occl=%r"
          % (cli.verify_base_frames, cli.verify_shrink, cli.verify_track_px,
             cli.verify_miss_tol, cli.verify_recent_frames, cli.verify_occlusion_tol))

    print("\n=== %s ===" % ("全部通过" if not FAILS else "有失败项: %s" % FAILS))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())

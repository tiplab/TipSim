#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最小示例: 小方块自由落体砸在 "tip.tactile.loong" 触觉阵列插件的独立测试底座 实时显示触觉热力图 +
3D 窗口。

跟其它 samples 一样直接读 mjData.sensordata, 不需要任何专用的读数据扩展模块。

用法:
    python loong96.py
"""
import argparse
import os
import sys
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "samples", "common"))
from tactile_ros2 import TactileRos2Publisher  # noqa: E402
from tactile_viewer import TactileViewer, add_renderer_args  # noqa: E402

SCENE = os.path.join(HERE, "..", "scene", "loong96.xml")
PLUGIN = os.path.join(REPO_ROOT, "lib", "libtip_tactile_loong.so")
ROWS, COLS = 12, 8
ROW_PITCH_MM, COL_PITCH_MM = 1.17, 1.2297  # 跟 scene/loong96.xml 里 sensor 的 coords 配置间距一致
DRAW_EVERY = 15

# 独立测试底座, 默认当食指指尖用(跟目标系统命名一致的 tactile_42 通道)。
ROS2_TOPIC = "/observation/right_hand/tactile_42"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_renderer_args(parser)
    args = parser.parse_args()

    mujoco.mj_loadPluginLibrary(PLUGIN)
    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)
    adr = m.sensor("loong96_tactile").adr[0] # 获取触觉传感器在 mjData.sensordata 中的起始地址

    viewer = TactileViewer(
        m,
        d,
        renderer=args.renderer,
        backend=args.backend,
        title="Loong96 tactile",
        model_path=SCENE,
    )

    ros2_pub = TactileRos2Publisher(m, d, [(ROS2_TOPIC, "loong96_tactile", ROWS, COLS)])

    try:
        k = 0
        while viewer.alive():
            mujoco.mj_step(m, d)
            k += 1
            if k % DRAW_EVERY == 0:
                viewer.update()
                g = d.sensordata[adr:adr + ROWS * COLS].reshape(ROWS, COLS) # 触觉阵列插件的传感器数据, 直接从 mjData.sensordata 里读, 不需要任何专用的读数据扩展模块
                print("t=%.2fs  total=%.2fN  active=%d" % (d.time, g.sum(), int((g > 1e-6).sum())))
    except StopIteration:
        pass
    finally:
        ros2_pub.stop()
        viewer.close()


if __name__ == "__main__":
    main()

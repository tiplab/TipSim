#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""universa 夹爪抓取 flexcomp 豆腐块示例: 单个 UniSense 2F-85 触觉夹爪悬空固定在一个沿世界
+Z 平移的 lift_joint 上(不挂机械臂), 反复"夹紧 -> 整体提起 -> 放回支架 -> 松开"挤压
samples/tip/scene/universa_grasp_jelly.xml 里用 <flexcomp> 生成的可形变"果冻块"(颜色用
材质 jelly_mat, 一开始搁在一个小支架上, 避免挤压前先自由落体掉走), 打开 3D 窗口, 同时把左右
两个传感器的触觉数据发布到 ROS2(用 octopus-host 查看触觉可视化, 见仓库 README)。

用法:
    python universa_grasp_jelly.py
"""
import argparse
import os
import sys
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "samples", "common"))
from tactile_ros2 import TactileRos2Publisher  # noqa: E402
from tactile_viewer import TactileViewer, add_renderer_args  # noqa: E402

SCENE = os.path.join(HERE, "..", "scene", "universa_grasp_jelly.xml")
PLUGIN = os.path.join(REPO_ROOT, "lib", "libtip_tactile_universa.so")
ROWS, COLS = 10, 8  # 跟 universa 默认 80 点(10x8, 2.5mm 间距)触点网格一致

# 两指分别对应右/左手的拇指指尖通道(跟目标系统命名一致)。
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_54", "right_finger_tactile", ROWS, COLS),
    ("/observation/left_hand/tactile_54", "left_finger_tactile", ROWS, COLS),
]
SETTLE_STEPS = 1000  
GRIP_MAX = 210.0     
GRIP_STEP = 0.15     
GRASP_FORCE_THRESHOLD = 0.1  
LIFT_HEIGHT = 0.08   
LIFT_STEP = 0.0002   
HOLD_STEPS = 300    
DRAW_EVERY = 15   


class Display(TactileViewer):
    """3D 窗口，支持 Filament 与 Classic 双后端。"""

    def __init__(self, m, d, renderer="filament", backend="opengl"):
        super().__init__(
            m,
            d,
            renderer=renderer,
            backend=backend,
            title="Universa grasp jelly",
            model_path=SCENE,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_renderer_args(parser)
    args = parser.parse_args()

    mujoco.mj_loadPluginLibrary(PLUGIN)
    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)

    act      = m.actuator("fingers_actuator").id
    lift_act = m.actuator("lift_actuator").id
    adr_l    = m.sensor("left_finger_tactile").adr[0]
    adr_r    = m.sensor("right_finger_tactile").adr[0]

    ros2_pub = TactileRos2Publisher(m, d, ROS2_TOPICS)
    disp = Display(m, d, renderer=args.renderer, backend=args.backend)
    try:
        step_count = 0

        def tactile():
            gl = d.sensordata[adr_l:adr_l + ROWS * COLS].reshape(ROWS, COLS)
            gr = d.sensordata[adr_r:adr_r + ROWS * COLS].reshape(ROWS, COLS)
            return gl, gr

        def advance(phase):
            nonlocal step_count
            mujoco.mj_step(m, d)
            step_count += 1
            if step_count % DRAW_EVERY == 0:
                disp.update()
            return disp.alive()

        print("豆腐块在支架上稳定……")
        d.ctrl[act] = 0.0
        d.ctrl[lift_act] = 0.0
        for _ in range(SETTLE_STEPS):
            if not advance("settling jelly on stand"):
                return

        print("循环挤压/提起/放下/松开豆腐块……(关掉 3D 窗口结束)")
        cycle = 0
        grip = 0.0
        lift = 0.0
        while disp.alive():
            cycle += 1
            # 1) 夹紧: 逐步闭合, 每步检查左右两垫的触觉总力是否都达到抓取力阈值, 达到就停止闭合
            while grip < GRIP_MAX:
                grip = min(grip + GRIP_STEP, GRIP_MAX)
                d.ctrl[act] = grip
                if not advance(f"SQUEEZE (cycle {cycle})"):
                    return
                gl, gr = tactile()
                if gl.sum() >= GRASP_FORCE_THRESHOLD and gr.sum() >= GRASP_FORCE_THRESHOLD:
                    break
            gl, gr = tactile()
            reason = "达到力阈值" if grip < GRIP_MAX else "到达 GRIP_MAX 兜底"
            print(f"[cycle {cycle}] 挤压到 grip={grip:.0f} ({reason})  left_total={gl.sum():.2f}N  right_total={gr.sum():.2f}N")
            for _ in range(HOLD_STEPS):
                if not advance(f"HOLD (cycle {cycle})"):
                    return
            # 2) 夹稳之后整体提起
            while lift < LIFT_HEIGHT:
                lift = min(lift + LIFT_STEP, LIFT_HEIGHT)
                d.ctrl[lift_act] = lift
                if not advance(f"LIFT (cycle {cycle})"):
                    return
            gl, gr = tactile()
            print(f"[cycle {cycle}] 提起到 {lift*1000:.0f}mm  left_total={gl.sum():.2f}N  right_total={gr.sum():.2f}N")
            for _ in range(HOLD_STEPS):
                if not advance(f"HOLD UP (cycle {cycle})"):
                    return
            # 3) 放回支架
            while lift > 0.0:
                lift = max(lift - LIFT_STEP, 0.0)
                d.ctrl[lift_act] = lift
                if not advance(f"LOWER (cycle {cycle})"):
                    return
            for _ in range(HOLD_STEPS):
                if not advance(f"HOLD DOWN (cycle {cycle})"):
                    return
            # 4) 松开
            while grip > 0.0:
                grip = max(grip - GRIP_STEP, 0.0)
                d.ctrl[act] = grip
                if not advance(f"RELEASE (cycle {cycle})"):
                    return
            for _ in range(HOLD_STEPS):
                if not advance(f"OPEN (cycle {cycle})"):
                    return
    except StopIteration:
        pass
    finally:
        disp.close()
        ros2_pub.stop()


if __name__ == "__main__":
    main()

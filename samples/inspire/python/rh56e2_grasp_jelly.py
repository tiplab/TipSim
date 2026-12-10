#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""灵巧手(inspire rh56e2)手背朝上, 用大拇指+食指指尖捏起柔性果冻示例
用法:
    python inspire_grasp_jelly.py
"""
import argparse
import os
import sys
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "samples", "common"))
from tactile_viewer import TactileViewer, add_renderer_args  # noqa: E402
SCENE = os.path.join(HERE, "..", "scene", "rh56e2_grasp_jelly.xml")
PLUGIN = os.path.join(REPO_ROOT, "lib", "libtip_tactile_loong.so")

# 要显示/参与捏取判断的触觉表面: 名字 -> (rows, cols), 跟 rh56e2.xml 里 <config key="size">
# 一致(见 rh56e2_hold_cylinder.py 的 SURFACE_SHAPES)。除了 zf(指腹)/zj(指尖)两块之外还有更靠指尖顶端
# 的 zd(3x3, 指尖最尖端的一小块)
SURFACES = {
    "sz_zf_touch_face": (10, 8), "sz_zj_touch_face": (12, 8), "sz_zd_touch_face": (3, 3),
    "dmz_zf_touch_face": (12, 8), "dmz_zj_touch_face": (12, 8), "dmz_zd_touch_face": (3, 3),
}
SURF_LABEL = {
    "sz_zf_touch_face": "Index pad", "sz_zj_touch_face": "Index tip", "sz_zd_touch_face": "Index tip-end",
    "dmz_zf_touch_face": "Thumb pad", "dmz_zj_touch_face": "Thumb tip", "dmz_zd_touch_face": "Thumb tip-end",
}

# zd(3x3) 居中补零至 8 列, 拼接在 zj(12x8) 上方, 以原 zj 话题发布 15x8 图像。
# 保持传感器原有行列顺序。
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_43", "sz_zf_touch_face_tactile", 10, 8),
    ("/observation/right_hand/tactile_42", "sz_zj_touch_face_tactile", 12, 8,
     ("sz_zd_touch_face_tactile", 3, 3)),
    ("/observation/right_hand/tactile_54", "dmz_zf_touch_face_tactile", 12, 8),
    ("/observation/right_hand/tactile_52", "dmz_zj_touch_face_tactile", 12, 8,
     ("dmz_zd_touch_face_tactile", 3, 3)),
]

SETTLE_STEPS = 1000   # 果冻先在支架上稳定这么多步, 手指(包括拇指)保持张开
DMZ_JD = -0.0          # 拇指根部合拢角(rad, dmz_jd_joint); 张开状态是这个关节范围的另一端
                       # (见 main() 里用 jnt_range 读取)。dmz_zf/dmz_zj(拇指两节自身屈曲)实测
                       # 弯曲方向是往手心外侧甩开、不是往食指方向靠, 会把捏取几何搞得更差, 所以
                       # 拇指的可见张合动作只靠 dmz_jd 这一个关节; 场景里 dmz_jd_joint 的活动
                       # 范围已经从原来的 10 度放宽到 45 度(rh56e2_grasp_jelly.xml), 单靠它就有
                       # 明显可见的摆动幅度。
SZ_MAX = 1.35          # 食指屈曲上限(rad)兜底, 达不到力阈值也不会无限屈曲下去
SZ_STEP = 0.0003       # 食指每步屈曲的增量(rad); 放得比较慢, 减少果冻被冲击弹飞的概率
GRASP_FORCE_THRESHOLD = 1.0   # N, 食指+拇指四块触觉表面合力到这个值就认为捏稳, 停止继续屈曲
LIFT_HEIGHT = 0.05     # 捏稳之后提起的高度(m)
LIFT_STEP = 0.000015    # 每步提升/放下的增量(m)
HOLD_STEPS = 300       # 捏紧到位/提起到位/放下到位/松开到位后各保持多少步
DRAW_EVERY = 15        # 每多少个物理步刷新一次 3D 窗口


class Display(TactileViewer):
    """3D 窗口，支持 Filament 与 Classic 双后端。"""

    def __init__(self, m, d, renderer="filament", backend="opengl"):
        super().__init__(
            m,
            d,
            renderer=renderer,
            backend=backend,
            title="RH56E2 grasp jelly",
            model_path=SCENE,
        )


def main(display_factory=Display, publish_ros2=True, renderer="filament", backend="opengl"):
    """运行抓取流程; 可替换显示器并关闭 ROS2 发布, 直接查看仿真触觉。"""
    mujoco.mj_loadPluginLibrary(PLUGIN)
    m = mujoco.MjModel.from_xml_path(SCENE)
    d = mujoco.MjData(m)

    sz_zf_act = m.actuator("sz_zf_actuator").id
    sz_zj_act = m.actuator("sz_zj_actuator").id
    dmz_jd_act = m.actuator("dmz_jd_actuator").id
    dmz_jd_joint = m.joint("dmz_jd_joint").id
    lift_act = m.actuator("lift_actuator").id

    adr = {key: m.sensor(key + "_tactile").adr[0] for key in SURFACES}

    # 拇指先是张开状态: dmz_jd_joint 关节范围两端里, range[0] 是张开、远离掌心/食指的那一端
    # (跟 rh56e2_hold_cylinder.py 里对同一个关节的用法一致), 这里把初始 qpos/ctrl 都设到这一端, 稳定
    # 阶段拇指是张开的, 直到 SQUEEZE 阶段才主动合拢到 DMZ_JD 对位角。
    dmz_jd_open = float(m.jnt_range[dmz_jd_joint][0])
    d.qpos[m.jnt_qposadr[dmz_jd_joint]] = dmz_jd_open
    d.ctrl[dmz_jd_act] = dmz_jd_open

    ros2_pub = None
    disp = None
    try:
        if publish_ros2:
            from tactile_ros2 import TactileRos2Publisher
            ros2_pub = TactileRos2Publisher(m, d, ROS2_TOPICS)
        disp = (display_factory(m, d, renderer=renderer, backend=backend)
                if display_factory is Display else display_factory(m, d))
        step_count = 0

        def tactile():
            return {key: d.sensordata[a:a + rows * cols].reshape(rows, cols)
                    for key, (rows, cols) in SURFACES.items()
                    for a in (adr[key],)}

        def advance(phase):
            nonlocal step_count
            mujoco.mj_step(m, d)
            step_count += 1
            if step_count % DRAW_EVERY == 0:
                disp.update()
            return disp.alive()

        print("果冻在支架上稳定……")
        d.ctrl[sz_zf_act] = 0.0
        d.ctrl[sz_zj_act] = 0.0
        d.ctrl[lift_act] = 0.0
        for _ in range(SETTLE_STEPS):
            if not advance("settling jelly on stand"):
                return

        print("循环捏紧/提起/放下/松开果冻……(关掉显示窗口结束)")
        cycle = 0
        sz_a = 0.0
        dmz_jd_a = dmz_jd_open
        # 拇指从张开到 DMZ_JD 对位角这段行程, 换算成一个每步的增量, 让它单独推进时跟食指的
        # SZ_STEP/SZ_MAX 走差不多的步数(纯粹为了两者节奏接近, 不是强制同步)。
        dmz_jd_step = abs(DMZ_JD - dmz_jd_open) / (SZ_MAX / SZ_STEP)
        lift = 0.0
        while disp.alive():
            cycle += 1
            # 1) 捏紧: 食指和拇指各自独立推进——哪一侧先摸到自己的力阈值(或先走到自己的行程
            # 上限)就自己先停住不再动, 另一侧继续动, 直到两侧都停了才算这一轮捏紧结束。
            sz_done = False
            dmz_done = False
            while not (sz_done and dmz_done):
                if not sz_done:
                    sz_a = min(sz_a + SZ_STEP, SZ_MAX)
                    d.ctrl[sz_zf_act] = -sz_a
                    d.ctrl[sz_zj_act] = -sz_a
                if not dmz_done:
                    dmz_jd_a = (min(dmz_jd_a + dmz_jd_step, DMZ_JD) if DMZ_JD > dmz_jd_a
                                else max(dmz_jd_a - dmz_jd_step, DMZ_JD))
                    d.ctrl[dmz_jd_act] = dmz_jd_a
                if not advance(f"SQUEEZE (cycle {cycle})"):
                    return
                grids_now = tactile()
                index_now = sum(float(grids_now[k].sum()) for k in ("sz_zf_touch_face", "sz_zj_touch_face", "sz_zd_touch_face"))
                thumb_now = sum(float(grids_now[k].sum()) for k in ("dmz_zf_touch_face", "dmz_zj_touch_face", "dmz_zd_touch_face"))
                if not sz_done and (index_now >= GRASP_FORCE_THRESHOLD or sz_a >= SZ_MAX):
                    sz_done = True
                if not dmz_done and (thumb_now >= GRASP_FORCE_THRESHOLD or dmz_jd_a == DMZ_JD):
                    dmz_done = True
            grids = tactile()
            sz_reason = "达到力阈值" if sz_a < SZ_MAX else "到达 SZ_MAX 兜底"
            dmz_reason = "达到力阈值" if dmz_jd_a != DMZ_JD else "到达 DMZ_JD 兜底"
            index_n = sum(float(grids[k].sum()) for k in ("sz_zf_touch_face", "sz_zj_touch_face", "sz_zd_touch_face"))
            thumb_n = sum(float(grids[k].sum()) for k in ("dmz_zf_touch_face", "dmz_zj_touch_face", "dmz_zd_touch_face"))
            print(f"[cycle {cycle}] 食指屈曲到 {sz_a:.2f}rad({sz_reason}) index={index_n:.2f}N  "
                  f"拇指合拢到 {dmz_jd_a:.2f}rad({dmz_reason}) thumb={thumb_n:.2f}N")
            for _ in range(HOLD_STEPS):
                if not advance(f"HOLD (cycle {cycle})"):
                    return
            # 2) 捏稳之后整体提起
            while lift < LIFT_HEIGHT:
                lift = min(lift + LIFT_STEP, LIFT_HEIGHT)
                d.ctrl[lift_act] = lift
                if not advance(f"LIFT (cycle {cycle})"):
                    return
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
            # 4) 松开: 食指和拇指各自独立往回松(捏紧阶段两者可能不是同时停的, 松开也不能再假设
            # 两者进度成比例), 回到下一轮开始前"大拇指张开"的姿态
            while sz_a > 0.0 or dmz_jd_a != dmz_jd_open:
                sz_a = max(sz_a - SZ_STEP, 0.0)
                dmz_jd_a = (min(dmz_jd_a + dmz_jd_step, dmz_jd_open) if dmz_jd_open > dmz_jd_a
                            else max(dmz_jd_a - dmz_jd_step, dmz_jd_open))
                d.ctrl[sz_zf_act] = -sz_a
                d.ctrl[sz_zj_act] = -sz_a
                d.ctrl[dmz_jd_act] = dmz_jd_a
                if not advance(f"RELEASE (cycle {cycle})"):
                    return
            for _ in range(HOLD_STEPS):
                if not advance(f"OPEN (cycle {cycle})"):
                    return
    except StopIteration:
        pass
    finally:
        if disp is not None:
            disp.close()
        if ros2_pub is not None:
            ros2_pub.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_renderer_args(parser)
    args = parser.parse_args()
    main(renderer=args.renderer, backend=args.backend)

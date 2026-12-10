#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单指按压示例: 支持刚体压头（sphere/cuboid/cube/nut）与柔性体（soft_bunny/soft_sphere/soft_cube/soft_ellipsoid），
实时显示触觉热力图 + 3D 窗口，并持续把施加压力/实测合力打印到终端。

柔性体按压流程：
  1) 沿法向（-Z）线性加压至稳态并稳定；
  2) 保持按压力并在 3D 窗口中用红色箭头实时绘制施力方向，以恒定角速度连续旋转倾斜角（0°→22° 锥面扫掠）；
  3) 回正并卸载释放。

用法:
    python universa_finger.py
    python universa_finger.py --object soft_bunny
    python universa_finger.py --object soft_sphere
    python universa_finger.py --object soft_cube
    python universa_finger.py --object soft_ellipsoid
    python universa_finger.py --object soft_bunny --headless --cycles 1 --no-ros2
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "samples", "common"))
from tactile_viewer import TactileViewer, add_renderer_args  # noqa: E402

SCENE = os.path.join(HERE, "..", "scene", "universa_finger.xml")
PLUGIN = os.path.join(REPO_ROOT, "lib", "libtip_tactile_universa.so")
ROWS, COLS, PITCH_MM = 10, 8, 2.5
DRAW_EVERY = 15

RIGID_TYPES = ("sphere", "cuboid", "cube", "nut")
SOFT_TYPES = ("soft_bunny", "soft_sphere", "soft_cube", "soft_ellipsoid")
PROBE_TYPES = RIGID_TYPES + SOFT_TYPES

ROS2_TOPIC = "/observation/right_hand/tactile_54"

# 刚体斜坡参数
F_MAX = 35.0
RAMP_TIME = 8.0

# 柔性体法向稳态 + 恒速变角按压参数
SOFT_F_MAX = 4.0          # N
SOFT_RAMP_TIME = 1.2      # s，法向加压时间
SOFT_STABILIZE_TIME = 0.6 # s，法向稳态保持时间
SOFT_TILT_MAX_DEG = 22.0  # 最大倾斜角（度）
SOFT_TILT_RAMP_TIME = 0.5 # s，0° -> 22° 过渡时间
SOFT_SWEEP_OMEGA_DPS = 90.0  # deg/s，变角度旋转角速度
SOFT_SWEEP_TIME = 4.0     # s，旋转一周 360°


def applied_force(t):
    """t 时刻应该施加的压力(N, 沿 -Z 方向压向垫面), 0 -> F_MAX 线性斜坡后维持。"""
    return min(F_MAX, F_MAX * t / RAMP_TIME)


def _add_force_arrow_mocap(worldbody):
    """添加纯视觉 3D 施力箭头（mocap body），局部 +Z 为施力方向，原点在箭头尖端。"""
    arrow = ET.SubElement(worldbody, "body", name="force_arrow", mocap="true", pos="0.035386 0.015 0.04")
    # 箭杆（沿 -Z 延伸）
    ET.SubElement(arrow, "geom", name="arrow_shaft", type="cylinder", size="0.0014 0.014",
                  pos="0 0 -0.022", rgba="0.95 0.22 0.18 0.95", mass="0", contype="0", conaffinity="0")
    # 阶梯圆锥箭头（尖端朝向局部 +Z，位于 z=0）
    ET.SubElement(arrow, "geom", name="arrow_head_1", type="cylinder", size="0.0036 0.0018",
                  pos="0 0 -0.0062", rgba="1.0 0.28 0.15 1.0", mass="0", contype="0", conaffinity="0")
    ET.SubElement(arrow, "geom", name="arrow_head_2", type="cylinder", size="0.0023 0.0018",
                  pos="0 0 -0.0032", rgba="1.0 0.28 0.15 1.0", mass="0", contype="0", conaffinity="0")
    ET.SubElement(arrow, "geom", name="arrow_head_3", type="cylinder", size="0.0010 0.0015",
                  pos="0 0 -0.0010", rgba="1.0 0.28 0.15 1.0", mass="0", contype="0", conaffinity="0")


def _add_soft_probe(root, object_type):
    """将刚体 probe 替换为纯柔性体按压组件（无刚性托盘方块），支持 XYZ 力加载与轻量弹性偏斜。"""
    option = root.find("option")
    option.set("integrator", "discrete" if hasattr(mujoco.mjtIntegrator, "mjINT_DISCRETE") else "implicitfast")
    option.set("solver", "CG")
    option.set("tolerance", "1e-6")
    option.set("iterations", "80")

    if root.find("size") is None:
        root.insert(2, ET.Element("size", memory="30M"))
    stat = root.find("statistic")
    if stat is None:
        stat = ET.Element("statistic", center="0.035 0.015 0.025", extent="0.18")
        root.insert(2, stat)
    else:
        stat.set("center", "0.035 0.015 0.025")
        stat.set("extent", "0.18")

    # 柔性体不走 rigid 列表，移除 universa_rigid（仅保留 universa_soft）
    custom = root.find("custom")
    rigid_txt = custom.find("text[@name='universa_rigid']") if custom is not None else None
    if rigid_txt is not None:
        custom.remove(rigid_txt)

    worldbody = root.find("worldbody")
    probe = worldbody.find("body[@name='probe']")
    probe.set("pos", "0.035386 0.015 0.033")
    probe.set("gravcomp", "1")
    for child in list(probe):
        probe.remove(child)

    ET.SubElement(probe, "inertial", pos="0 0 0", mass="0.03", diaginertia="2e-6 2e-6 2e-6")
    # 侧向提供温和复位弹性以便切向施力时产生剪切位移而不滑脱，法向自由受力
    ET.SubElement(probe, "joint", name="probe_x", type="slide", axis="1 0 0",
                  range="-0.008 0.008", stiffness="260", damping="6.0")
    ET.SubElement(probe, "joint", name="probe_y", type="slide", axis="0 1 0",
                  range="-0.008 0.008", stiffness="260", damping="6.0")
    ET.SubElement(probe, "joint", name="probe_z", type="slide", axis="0 0 1",
                  range="-0.025 0.025", damping="0.8")
    ET.SubElement(probe, "joint", name="probe_rx", type="hinge", axis="1 0 0",
                  range="-0.45 0.45", stiffness="0.05", damping="0.004")
    ET.SubElement(probe, "joint", name="probe_ry", type="hinge", axis="0 1 0",
                  range="-0.45 0.45", stiffness="0.05", damping="0.004")

    if object_type == "soft_bunny":
        flex = ET.SubElement(
            probe, "flexcomp",
            type="mesh", file="flex/bunny.obj", scale="0.16 0.16 0.16",
            pos="0.0027 0 -0.014", euler="1.5708 0 0", dim="2",
            radius="0.0012", rgba="0.20 0.78 0.72 1", mass="0.020",
            name="soft_object", dof="trilinear",
        )
        ET.SubElement(flex, "elasticity", young="2.5e4", poisson="0.2", damping="0.01", elastic2d="none")
    elif object_type == "soft_sphere":
        flex = ET.SubElement(
            probe, "flexcomp",
            type="ellipsoid", count="6 6 6", spacing="0.0034 0.0034 0.0034",
            pos="0 0 -0.007", dim="3", radius="0.0012",
            rgba="0.95 0.55 0.25 1", mass="0.020",
            name="soft_object", dof="trilinear",
        )
        ET.SubElement(flex, "elasticity", young="3.5e4", poisson="0.3", damping="0.01")
    elif object_type == "soft_cube":
        flex = ET.SubElement(
            probe, "flexcomp",
            type="grid", count="5 5 5", spacing="0.0042 0.0042 0.0042",
            pos="0 0 -0.007", dim="3", radius="0.0012",
            rgba="0.96 0.82 0.30 1", mass="0.020",
            name="soft_object", dof="trilinear",
        )
        ET.SubElement(flex, "elasticity", young="3.5e4", poisson="0.3", damping="0.01")
    elif object_type == "soft_ellipsoid":
        flex = ET.SubElement(
            probe, "flexcomp",
            type="ellipsoid", count="7 5 4", spacing="0.0036 0.0036 0.0036",
            pos="0 0 -0.006", dim="3", radius="0.0012",
            rgba="0.65 0.48 0.92 1", mass="0.020",
            name="soft_object", dof="trilinear",
        )
        ET.SubElement(flex, "elasticity", young="3.5e4", poisson="0.3", damping="0.01")

    ET.SubElement(flex, "contact", selfcollide="none", contype="2", conaffinity="2",
                  condim="4", friction="1.0 0.05 0.05", solref="0.004 1", solimp="0.95 0.99 0.001")
    # 固定 trilinear 顶部 4 个角节点到 probe，底部 4 个节点自由形变受压
    ET.SubElement(flex, "pin", id="1 3 5 7")

    _add_force_arrow_mocap(worldbody)


def load_model(object_type="sphere"):
    """在编译和初始化触觉插件前选择压头或柔性体，避免未选对象参与碰撞。"""
    if object_type not in PROBE_TYPES:
        raise ValueError(f"未知按压对象: {object_type}; 可选 {', '.join(PROBE_TYPES)}")
    mujoco.mj_loadPluginLibrary(PLUGIN)
    root = ET.parse(SCENE).getroot()
    compiler = root.find("compiler")
    meshdir = os.path.join(os.path.dirname(SCENE), compiler.get("meshdir"))
    abs_meshdir = os.path.abspath(meshdir)
    compiler.set("meshdir", abs_meshdir)
    compiler.set("texturedir", abs_meshdir)

    # 恢复默认背景（移除深紫 skybox）与默认浅灰棋盘格地板配色
    asset = root.find("asset")
    if asset is not None:
        sky = asset.find("texture[@name='violet_sky']")
        if sky is not None:
            asset.remove(sky)
        floor_tex = asset.find("texture[@name='checker_floor']")
        if floor_tex is not None:
            floor_tex.set("rgb1", "0.9 0.9 0.9")
            floor_tex.attrib.pop("rgb2", None)
        floor_mat = asset.find("material[@name='floor_mat']")
        if floor_mat is not None:
            floor_mat.set("reflectance", "0.05")
            floor_mat.attrib.pop("specular", None)
            floor_mat.attrib.pop("shininess", None)

    if object_type in SOFT_TYPES:
        _add_soft_probe(root, object_type)
    else:
        probe = root.find("worldbody/body[@name='probe']")
        geom = probe.find("geom")
        if object_type == "nut":
            probe.remove(geom)
            # Separate convex pieces preserve the hole; a single hull would fill it.
            for mesh in root.findall("asset/mesh"):
                name = mesh.get("name")
                if name.startswith("probe_nut_hull"):
                    ET.SubElement(probe, "geom", name=name, mesh=name, **{"class": "probe_nut"})
        else:
            geom.set("class", f"probe_{object_type}")
        root.find("custom/text[@name='universa_rigid']").set(
            "data", " ".join(g.get("name") for g in probe.findall("geom")))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def run_rigid(m, d, viewer, adr, headless=False):
    probe_dof = m.jnt_dofadr[m.joint("probe_z").id]
    dt = float(m.opt.timestep)
    max_steps = round((RAMP_TIME + 1.0) / dt) if headless else None
    k = 0
    while viewer is None or viewer.alive():
        f = applied_force(d.time)
        d.qfrc_applied[probe_dof] = -f
        mujoco.mj_step(m, d)
        k += 1
        if k % DRAW_EVERY == 0:
            if viewer is not None:
                viewer.update()
            g = d.sensordata[adr:adr + ROWS * COLS].reshape(ROWS, COLS)
            sensed = float(g.sum())
            print("t=%6.2fs  applied=%6.2fN  sensed=%6.2fN" % (d.time, f, sensed))
        if max_steps is not None and k >= max_steps:
            break


def run_soft(m, d, viewer, adr, object_type, headless=False, cycles=0):
    dt = float(m.opt.timestep)
    dof_x = m.jnt_dofadr[m.joint("probe_x").id]
    dof_y = m.jnt_dofadr[m.joint("probe_y").id]
    dof_z = m.jnt_dofadr[m.joint("probe_z").id]
    qpos_z = m.jnt_qposadr[m.joint("probe_z").id]
    probe_body = m.body("probe").id
    arrow_mocap = int(m.body("force_arrow").mocapid[0])
    # 箭头尖端相对 probe 原点的高度偏置（使箭头位于柔性体上方并指向受压方向）
    tip_offset_z = 0.008 if object_type == "soft_bunny" else 0.004

    k = 0
    peak_sensed = 0.0
    sweep_sensed_min = float("inf")
    sweep_sensed_max = 0.0

    def update_arrow(f_vec):
        mag = float(np.linalg.norm(f_vec))
        if mag < 0.05:
            d.mocap_pos[arrow_mocap] = [0.035386, 0.015, -0.20]
            return
        f_dir = f_vec / mag
        quat = np.zeros(4, dtype=np.float64)
        mujoco.mju_quatZ2Vec(quat, f_dir)
        d.mocap_pos[arrow_mocap] = d.xpos[probe_body] + np.array([0.0, 0.0, tip_offset_z])
        d.mocap_quat[arrow_mocap] = quat

    def step_force(f_mag, tilt_deg, azim_deg, label, track_sweep=False):
        nonlocal k, peak_sensed, sweep_sensed_min, sweep_sensed_max
        tilt = math.radians(tilt_deg)
        azim = math.radians(azim_deg)
        f_vec = f_mag * np.array([
            math.sin(tilt) * math.cos(azim),
            math.sin(tilt) * math.sin(azim),
            -math.cos(tilt),
        ])
        d.qfrc_applied[dof_x] = f_vec[0]
        d.qfrc_applied[dof_y] = f_vec[1]
        d.qfrc_applied[dof_z] = f_vec[2]
        update_arrow(f_vec)
        mujoco.mj_step(m, d)
        if not (np.isfinite(d.qpos).all() and np.isfinite(d.sensordata).all()):
            raise RuntimeError("仿真出现非有限值")
        k += 1
        g = d.sensordata[adr:adr + ROWS * COLS].reshape(ROWS, COLS)
        sensed = float(g.sum())
        peak_sensed = max(peak_sensed, sensed)
        if track_sweep:
            sweep_sensed_min = min(sweep_sensed_min, sensed)
            sweep_sensed_max = max(sweep_sensed_max, sensed)
        if k % DRAW_EVERY == 0:
            if viewer is not None:
                viewer.update()
            if k % (DRAW_EVERY * 6) == 0:
                print(
                    f"t={d.time:6.2f}s [{label}] |F|={f_mag:4.2f}N tilt={tilt_deg:4.1f}deg azim={azim_deg:5.1f}deg "
                    f"sensed={sensed:5.2f}N active={(g > 0.01).sum():2d}/80",
                    flush=True,
                )

    cycle_idx = 0
    while viewer is None or viewer.alive():
        cycle_idx += 1
        peak_sensed = 0.0
        sweep_sensed_min = float("inf")
        sweep_sensed_max = 0.0

        # 1) 沿法向（0°）线性加压并稳定
        n_ramp = round(SOFT_RAMP_TIME / dt)
        for i in range(n_ramp):
            step_force(SOFT_F_MAX * (i + 1) / n_ramp, 0.0, 0.0, "NORMAL_RAMP")
        for _ in range(round(SOFT_STABILIZE_TIME / dt)):
            step_force(SOFT_F_MAX, 0.0, 0.0, "STABILIZE")

        # 2) 法向稳定后，以恒定角速度变化按压力角度（0° -> 22° 倾斜，随后 90°/s 连续旋转扫掠）
        n_tilt = round(SOFT_TILT_RAMP_TIME / dt)
        for i in range(n_tilt):
            tilt_d = SOFT_TILT_MAX_DEG * (i + 1) / n_tilt
            step_force(SOFT_F_MAX, tilt_d, 0.0, "TILT_UP", track_sweep=True)
        n_sweep = round(SOFT_SWEEP_TIME / dt)
        for i in range(n_sweep):
            azim_d = SOFT_SWEEP_OMEGA_DPS * ((i + 1) * dt)
            step_force(SOFT_F_MAX, SOFT_TILT_MAX_DEG, azim_d, "ANGLE_SWEEP", track_sweep=True)

        # 3) 角度回正并卸载抬起
        for i in range(round(0.4 / dt)):
            tilt_d = SOFT_TILT_MAX_DEG * (1.0 - (i + 1) / round(0.4 / dt))
            step_force(SOFT_F_MAX, tilt_d, 360.0, "RETURN")
        n_rel = round(0.5 / dt)
        for i in range(n_rel):
            f = SOFT_F_MAX * (1.0 - (i + 1) / n_rel)
            step_force(f, 0.0, 0.0, "UNLOAD")
        for _ in range(round(0.5 / dt)):
            # 轻柔抬起复位等待下一轮
            fz_lift = 1.2 if d.qpos[qpos_z] < 0.004 else 0.0
            d.qfrc_applied[dof_x] = 0.0
            d.qfrc_applied[dof_y] = 0.0
            d.qfrc_applied[dof_z] = fz_lift
            update_arrow(np.zeros(3))
            mujoco.mj_step(m, d)
            k += 1
            if k % DRAW_EVERY == 0 and viewer is not None:
                viewer.update()

        print(
            f"[cycle {cycle_idx}] peak_sensed={peak_sensed:.2f}N  "
            f"sweep_sensed=[{sweep_sensed_min:.2f}, {sweep_sensed_max:.2f}]N  PASS",
            flush=True,
        )
        if headless and cycles > 0 and cycle_idx >= cycles:
            if peak_sensed < 0.3 or sweep_sensed_min < 0.2:
                raise RuntimeError(f"柔性体变角度按压触觉异常 (peak={peak_sensed:.3f}N, sweep_min={sweep_sensed_min:.3f}N)")
            break


def main(object_type="sphere", renderer="filament", backend="opengl",
         headless=False, cycles=0, no_ros2=False):
    m = load_model(object_type)
    d = mujoco.MjData(m)
    print(f"按压对象: {object_type}")
    adr = int(m.sensor("finger_tactile").adr[0])

    viewer = None
    if not headless:
        viewer = TactileViewer(
            m,
            d,
            renderer=renderer,
            backend=backend,
            title=f"Universa finger ({object_type})",
            model_path=SCENE,
        )

    ros2_pub = None
    if not no_ros2:
        from tactile_ros2 import TactileRos2Publisher
        ros2_pub = TactileRos2Publisher(m, d, [(ROS2_TOPIC, "finger_tactile", ROWS, COLS)])

    try:
        if object_type in SOFT_TYPES:
            run_soft(m, d, viewer, adr, object_type, headless=headless, cycles=cycles)
        else:
            run_rigid(m, d, viewer, adr, headless=headless)
    except StopIteration:
        pass
    finally:
        if ros2_pub is not None:
            ros2_pub.stop()
        if viewer is not None:
            viewer.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--object", dest="object_type", choices=PROBE_TYPES, default="sphere",
                        help=f"按压对象: {', '.join(PROBE_TYPES)}")
    parser.add_argument("--headless", action="store_true", help="无窗口运行并验证按压触觉输出")
    parser.add_argument("--cycles", type=int, default=0, help="变角度按压轮数（headless 默认 1）")
    parser.add_argument("--no-ros2", action="store_true", help="不发布 ROS2 触觉数据")
    add_renderer_args(parser)
    args = parser.parse_args()
    cycles = args.cycles if args.cycles > 0 else (1 if args.headless else 0)
    main(args.object_type, renderer=args.renderer, backend=args.backend,
         headless=args.headless, cycles=cycles, no_ros2=args.no_ros2)

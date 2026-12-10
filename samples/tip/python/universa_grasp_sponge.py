#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""UniSense 夹爪抓取白色桌子上的海绵块，提起后在盘子上往复擦拭，再放回桌面并松开。

    python samples/tip/python/universa_grasp_sponge.py
    python samples/tip/python/universa_grasp_sponge.py --headless --cycles 1
    python samples/tip/python/universa_grasp_sponge.py --no-ros2

通过双侧触觉闭环将夹持力稳定在目标阈值附近，避免过度压溃海绵；GUI 默认循环演示，
headless 默认运行一轮并验证海绵抓起、擦拭盘子、放回与释放全过程。
"""

import argparse
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "samples/common"))
from tactile_viewer import TactileViewer, add_renderer_args  # noqa: E402
SCENE = REPO_ROOT / "samples/tip/scene/universa_grasp_sponge.xml"
PLUGIN = REPO_ROOT / "lib/libtip_tactile_universa.so"
ROWS, COLS = 10, 8
GRIP_MAX = 230.0
TARGET_FORCE = 0.25  # N per pad
MIN_FORCE, MAX_FORCE = 0.12, 0.8
LIFT_HEIGHT, LIFT_SPEED = 0.08, 0.08  # m, m/s
MOVE_SPEED = 0.12  # m/s
PLATE_OFFSET_X = 0.22  # 从桌面海绵位 (-0.12) 移动到盘子中心 (+0.10)
WIPE_LIFT_Z = 0.003    # 擦盘子时的抬升高度 (盘底 z=0.753, 轻压接触盘面)
WIPE_AMP_X = 0.028     # 盘内往复擦拭 X 幅度 (m)
WIPE_AMP_Y = 0.012     # 盘内往复擦拭 Y 幅度 (m)
WIPE_SPEED = 0.09      # 擦拭速度 (m/s)
TABLE_TOP_Z = 0.750
DRAW_EVERY = 15
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_54", "right_finger_tactile", ROWS, COLS),
    ("/observation/left_hand/tactile_54", "left_finger_tactile", ROWS, COLS),
]


def _expand_skin_for_filament(skin):
    """MuJoCo 3.15 Filament 对 <skin> 的 IndexBuffer 要求顶点数 == 面数 * 3；
    将共享顶点的 skin 展开为逐三角形独立顶点，保留六面 UV 贴图且兼容 Filament。"""
    verts = skin.get("vertex", "").split()
    texs = skin.get("texcoord", "").split()
    faces = [int(x) for x in skin.get("face", "").split()]
    if not faces or len(verts) == len(faces) * 3:
        return
    old_to_new = {}
    new_verts = []
    new_texs = []
    for new_idx, old_idx in enumerate(faces):
        old_to_new.setdefault(old_idx, []).append(new_idx)
        new_verts.extend(verts[3 * old_idx:3 * old_idx + 3])
        if texs:
            new_texs.extend(texs[2 * old_idx:2 * old_idx + 2])
    skin.set("vertex", " ".join(new_verts))
    if new_texs:
        skin.set("texcoord", " ".join(new_texs))
    skin.set("face", " ".join(str(i) for i in range(len(faces))))
    for bone in skin.findall("bone"):
        vids = [int(x) for x in bone.get("vertid", "").split()]
        weights = bone.get("vertweight", "").split()
        new_vids, new_weights = [], []
        for vid, w in zip(vids, weights):
            for new_idx in old_to_new.get(vid, ()):
                new_vids.append(str(new_idx))
                new_weights.append(w)
        bone.set("vertid", " ".join(new_vids))
        bone.set("vertweight", " ".join(new_weights))


def load_model(renderer="filament"):
    integrator = ("discrete" if hasattr(mujoco.mjtIntegrator, "mjINT_DISCRETE")
                  else "implicitfast")
    root = ET.parse(SCENE).getroot()
    option = root.find("option")
    option.set("integrator", integrator)
    compiler = root.find("compiler")
    meshdir = Path(compiler.get("meshdir", "."))
    compiler.set("meshdir", str((SCENE.parent / meshdir).resolve()))
    compiler.set("texturedir", str((SCENE.parent / meshdir).resolve()))
    if renderer == "filament":
        for skin in root.findall("./deformable/skin"):
            _expand_skin_for_filament(skin)
    print(f"[sponge] MuJoCo {mujoco.__version__}: integrator={integrator}", flush=True)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Display(TactileViewer):
    def __init__(self, model, data, renderer="filament", backend="opengl"):
        super().__init__(
            model,
            data,
            renderer=renderer,
            backend=backend,
            title="Universa grasp sponge",
            lookat=(0.0, 0.0, 0.79),
            distance=0.65,
            azimuth=130,
            elevation=-25,
            model_path=SCENE,
        )


class SpongeDemo:
    def __init__(self, model, data, display=None):
        self.model, self.data, self.display = model, data, display
        self.dt = float(model.opt.timestep)
        self.grip_act = model.actuator("fingers_actuator").id
        self.lift_act = model.actuator("lift_actuator").id
        self.move_x_act = model.actuator("move_x_actuator").id
        self.move_y_act = model.actuator("move_y_actuator").id
        self.addresses = []
        for name in ("left_finger_tactile", "right_finger_tactile"):
            sensor = model.sensor(name)
            if int(sensor.dim[0]) != ROWS * COLS:
                raise ValueError(f"{name} 必须有 {ROWS * COLS} 个触觉点")
            self.addresses.append(int(sensor.adr[0]))
        sponge = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX, "sponge")
        if sponge < 0 or int(model.flex_dim[sponge]) != 3:
            raise ValueError("sponge 必须是三维 flex")
        start = int(model.flex_vertadr[sponge])
        self.vertices = slice(start, start + int(model.flex_vertnum[sponge]))
        self.grip = 0.0
        self.steps = 0

    def grids(self):
        return [self.data.sensordata[a:a + ROWS * COLS].reshape(ROWS, COLS)
                for a in self.addresses]

    def forces(self):
        return [float(grid.sum()) for grid in self.grids()]

    def feedback(self, allow_open=True):
        min_f = min(self.forces())
        if min_f < TARGET_FORCE:
            delta = np.clip(180.0 * (TARGET_FORCE - min_f) * self.dt, 0.0, 90.0 * self.dt)
            self.grip = float(np.clip(self.grip + delta, 0.0, GRIP_MAX))
        elif allow_open and min_f > MAX_FORCE:
            delta = np.clip(40.0 * (min_f - MAX_FORCE) * self.dt, 0.0, 20.0 * self.dt)
            self.grip = float(np.clip(self.grip - delta, 0.0, GRIP_MAX))
        self.data.ctrl[self.grip_act] = self.grip

    def advance(self, phase, feedback=False, allow_open=True):
        if feedback:
            self.feedback(allow_open=allow_open)
        mujoco.mj_step(self.model, self.data)
        self.steps += 1
        if self.steps % DRAW_EVERY == 0:
            arrays = (self.data.qpos, self.data.qvel, self.data.sensordata,
                      self.data.flexvert_xpos[self.vertices])
            if not all(np.isfinite(array).all() for array in arrays):
                raise RuntimeError("仿真出现非有限值")
            if np.any(self.data.warning.number):
                raise RuntimeError(f"MuJoCo 数值警告: {self.data.warning.number}")
            if self.display is not None:
                self.display.update()
                deadline = self.wall_start + self.data.time
                time.sleep(max(0.0, deadline - time.monotonic()))

    def hold(self, duration, phase, feedback=False, allow_open=True):
        for _ in range(round(duration / self.dt)):
            self.advance(phase, feedback, allow_open=allow_open)

    def move_lift(self, target, phase):
        current = float(self.data.ctrl[self.lift_act])
        while abs(target - current) > 1e-10:
            current += float(np.clip(target - current, -LIFT_SPEED * self.dt,
                                     LIFT_SPEED * self.dt))
            self.data.ctrl[self.lift_act] = current
            self.advance(phase, feedback=True, allow_open=False)

    def move_xy(self, target_x, target_y, phase, speed=MOVE_SPEED):
        cx = float(self.data.ctrl[self.move_x_act])
        cy = float(self.data.ctrl[self.move_y_act])
        while abs(target_x - cx) > 1e-10 or abs(target_y - cy) > 1e-10:
            dx = target_x - cx
            dy = target_y - cy
            dist = float(np.hypot(dx, dy))
            step = min(dist, speed * self.dt)
            if dist > 1e-12:
                cx += dx / dist * step
                cy += dy / dist * step
            self.data.ctrl[self.move_x_act] = cx
            self.data.ctrl[self.move_y_act] = cy
            self.advance(phase, feedback=True, allow_open=False)

    def cycle(self, number):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.grip = 0.0
        self.wall_start = time.monotonic()
        self.hold(0.4, "SETTLE")
        initial_z = float(self.data.flexvert_xpos[self.vertices, 2].mean())
        rest_width = float(
            self.data.flexvert_xpos[self.vertices, 0].max()
            - self.data.flexvert_xpos[self.vertices, 0].min()
        )

        stable = 0
        for _ in range(round(4.0 / self.dt)):
            self.advance("GRASP", feedback=True)
            left, right = self.forces()
            in_range = min(left, right) >= MIN_FORCE and max(left, right) <= MAX_FORCE * 1.5
            stable = stable + 1 if in_range else 0
            if stable * self.dt >= 0.08:
                break
        else:
            raise RuntimeError(f"双侧触觉未稳定达到抓取阈值 (L={left:.3f}N, R={right:.3f}N)")
        self.hold(0.3, "HOLD GRASP", feedback=True, allow_open=False)
        compressed_width = float(
            self.data.flexvert_xpos[self.vertices, 0].max()
            - self.data.flexvert_xpos[self.vertices, 0].min()
        )
        self.move_lift(LIFT_HEIGHT, "LIFT")
        self.hold(0.5, "HOLD UP", feedback=True, allow_open=False)

        z = self.data.flexvert_xpos[self.vertices, 2]
        rise = float(z.mean()) - initial_z
        clearance = float(z.min()) - TABLE_TOP_Z
        left, right = self.forces()
        comp_pct = max(0.0, (rest_width - compressed_width) / max(rest_width, 1e-6) * 100.0)
        print(f"[cycle {number}] 提起: mean_rise={rise * 1000:.1f}mm  "
              f"clearance={clearance * 1000:.1f}mm  comp={comp_pct:.1f}%  "
              f"L={left:.3f}N R={right:.3f}N", flush=True)
        if rise < 0.04 or clearance < 0.02 or min(left, right) < 0.05:
            raise RuntimeError("海绵未稳定离开桌面或已滑落")

        # 移动到盘子上方 -> 落下贴紧盘底 -> 来回擦拭盘子
        self.move_xy(PLATE_OFFSET_X, 0.0, "MOVE TO PLATE")
        self.move_lift(WIPE_LIFT_Z, "LOWER TO PLATE")
        wipe_waypoints = [
            (PLATE_OFFSET_X + WIPE_AMP_X,  WIPE_AMP_Y),
            (PLATE_OFFSET_X - WIPE_AMP_X,  WIPE_AMP_Y),
            (PLATE_OFFSET_X + WIPE_AMP_X, -WIPE_AMP_Y),
            (PLATE_OFFSET_X - WIPE_AMP_X, -WIPE_AMP_Y),
            (PLATE_OFFSET_X + WIPE_AMP_X,  0.0),
            (PLATE_OFFSET_X - WIPE_AMP_X,  0.0),
            (PLATE_OFFSET_X,               0.0),
        ]
        wipe_xs = []
        for wx, wy in wipe_waypoints:
            self.move_xy(wx, wy, "WIPE PLATE", speed=WIPE_SPEED)
            self.hold(0.08, "WIPE PLATE", feedback=True, allow_open=False)
            wipe_xs.append(float(self.data.flexvert_xpos[self.vertices, 0].mean()))
        wipe_span = max(wipe_xs) - min(wipe_xs)
        wipe_l, wipe_r = self.forces()
        print(f"[cycle {number}] 擦拭盘子: wipe_span={wipe_span * 1000:.1f}mm  "
              f"L={wipe_l:.3f}N R={wipe_r:.3f}N", flush=True)
        if wipe_span < 0.03 or min(wipe_l, wipe_r) < 0.05:
            raise RuntimeError("擦拭盘子过程中海绵滑落或移动幅度不足")

        # 抬起 -> 回到桌面原位 -> 放下 -> 松开
        self.move_lift(LIFT_HEIGHT, "LIFT FROM PLATE")
        self.move_xy(0.0, 0.0, "RETURN")
        self.move_lift(0.0, "LOWER")
        self.hold(0.3, "HOLD DOWN", feedback=True)
        while self.grip > 0.0:
            self.grip = max(0.0, self.grip - 150.0 * self.dt)
            self.data.ctrl[self.grip_act] = self.grip
            self.advance("RELEASE")
        self.hold(0.5, "RELEASED")
        if max(self.forces()) > 0.02:
            raise RuntimeError("松开后仍有触觉接触力")
        released_z = float(self.data.flexvert_xpos[self.vertices, 2].mean())
        if released_z > initial_z + 0.02:
            raise RuntimeError("松开后海绵未落回桌面")
        print(f"[cycle {number}] PASS: 海绵抓取、擦拭盘子、放回、释放；无数值警告", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--headless", action="store_true", help="无窗口运行并验证抓取结果")
    parser.add_argument("--cycles", type=int, help="演示轮数；GUI 默认无限循环，headless 默认 1")
    parser.add_argument("--no-ros2", action="store_true", help="不发布 ROS2 触觉数据")
    add_renderer_args(parser)
    parser.add_argument("--plugin", type=Path,
                        default=Path(os.environ.get("TIP_UNIVERSA_PLUGIN", str(PLUGIN))))
    args = parser.parse_args(argv)
    cycles = args.cycles if args.cycles is not None else (1 if args.headless else 0)
    if cycles < 0 or (args.headless and cycles == 0):
        parser.error("cycles 必须非负，headless 必须指定有限的正轮数")
    if not args.plugin.is_file():
        parser.error(f"找不到插件 {args.plugin}，请先构建 tip_tactile_universa")
    mujoco.mj_loadPluginLibrary(str(args.plugin.resolve()))
    model = load_model(renderer=args.renderer)
    data = mujoco.MjData(model)
    display = None
    publisher = None
    try:
        if not args.headless:
            display = Display(model, data, renderer=args.renderer, backend=args.backend)
        if not args.no_ros2:
            from tactile_ros2 import TactileRos2Publisher
            publisher = TactileRos2Publisher(model, data, ROS2_TOPICS,
                                             node_name="sponge_tactile_bridge")
        demo = SpongeDemo(model, data, display)
        number = 0
        while cycles == 0 or number < cycles:
            number += 1
            demo.cycle(number)
        return 0
    except StopIteration:
        return 0
    except (RuntimeError, ValueError, ImportError) as error:
        print(f"sponge demo: {error}", file=sys.stderr)
        return 1
    finally:
        if publisher is not None:
            publisher.stop()
        if display is not None:
            display.close()


if __name__ == "__main__":
    raise SystemExit(main())

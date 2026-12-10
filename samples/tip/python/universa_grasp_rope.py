#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""UniSense 夹爪抓取柔性尼龙绳（flexcomp 一维柔性绳），两头初始搭挂在两侧支架上，提起、悬垂、放回、松开。

    python samples/tip/python/universa_grasp_rope.py
    python samples/tip/python/universa_grasp_rope.py --headless --cycles 1
    python samples/tip/python/universa_grasp_rope.py --no-ros2

通过双侧触觉闭环（带低通滤波与死区）将夹持力稳定在目标阈值附近，避免抖动、穿模或滑落；
GUI 默认循环演示并发布 ROS2 触觉话题，headless 默认运行一轮并验证尼龙绳被稳定提起与释放。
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

SCENE = REPO_ROOT / "samples/tip/scene/universa_grasp_rope.xml"
PLUGIN = REPO_ROOT / "lib/libtip_tactile_universa.so"
ROWS, COLS = 10, 8
GRIP_MAX = 245.0
TARGET_FORCE = 0.25  # N per pad
MIN_FORCE, MAX_FORCE = 0.12, 0.8
LIFT_HEIGHT, LIFT_SPEED = 0.18, 0.08  # m, m/s
STAND_PEG_Z = 0.160
DRAW_EVERY = 15
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_54", "right_finger_tactile", ROWS, COLS),
    ("/observation/left_hand/tactile_54", "left_finger_tactile", ROWS, COLS),
]


def load_model():
    integrator = ("discrete" if hasattr(mujoco.mjtIntegrator, "mjINT_DISCRETE")
                  else "implicitfast")
    root = ET.parse(SCENE).getroot()
    option = root.find("option")
    option.set("integrator", integrator)
    compiler = root.find("compiler")
    meshdir = Path(compiler.get("meshdir", "."))
    resolved_assets = str((SCENE.parent / meshdir).resolve())
    compiler.set("meshdir", resolved_assets)
    compiler.set("texturedir", resolved_assets)
    print(f"[rope] MuJoCo {mujoco.__version__}: integrator={integrator}", flush=True)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Display(TactileViewer):
    def __init__(self, model, data, renderer="filament", backend="opengl"):
        super().__init__(
            model,
            data,
            renderer=renderer,
            backend=backend,
            title="Universa grasp rope",
            lookat=(0.0, 0.0, 0.18),
            distance=0.58,
            azimuth=135,
            elevation=-20,
            model_path=SCENE,
        )


class RopeDemo:
    def __init__(self, model, data, display=None):
        self.model, self.data, self.display = model, data, display
        self.dt = float(model.opt.timestep)
        self.grip_act = model.actuator("fingers_actuator").id
        self.lift_act = model.actuator("lift_actuator").id
        self.addresses = []
        for name in ("left_finger_tactile", "right_finger_tactile"):
            sensor = model.sensor(name)
            if int(sensor.dim[0]) != ROWS * COLS:
                raise ValueError(f"{name} 必须有 {ROWS * COLS} 个触觉点")
            self.addresses.append(int(sensor.adr[0]))
        rope = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX, "rope")
        if rope < 0 or int(model.flex_dim[rope]) != 1:
            raise ValueError("rope 必须是一维 flexcomp")
        start = int(model.flex_vertadr[rope])
        self.num_vertices = int(model.flex_vertnum[rope])
        self.vertices = slice(start, start + self.num_vertices)
        self.grip = 0.0
        self.filtered_min_force = 0.0
        self.steps = 0

    def grids(self):
        return [self.data.sensordata[a:a + ROWS * COLS].reshape(ROWS, COLS)
                for a in self.addresses]

    def forces(self):
        return [float(grid.sum()) for grid in self.grids()]

    def feedback(self, allow_open=True):
        raw_min = min(self.forces())
        self.filtered_min_force = 0.80 * self.filtered_min_force + 0.20 * raw_min
        min_f = self.filtered_min_force
        if min_f < 0.02:
            delta = 90.0 * self.dt
            self.grip = float(np.clip(self.grip + delta, 0.0, GRIP_MAX))
        elif min_f < TARGET_FORCE:
            delta = np.clip(120.0 * (TARGET_FORCE - min_f) * self.dt, 0.0, 40.0 * self.dt)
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

    def cycle(self, number):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.grip = 0.0
        self.filtered_min_force = 0.0
        self.wall_start = time.monotonic()
        self.hold(0.5, "SETTLE")
        initial_mid_z = float(self.data.flexvert_xpos[self.vertices, 2][self.num_vertices // 2])
        initial_z = float(self.data.flexvert_xpos[self.vertices, 2].mean())

        stable = 0
        left = right = 0.0
        for _ in range(round(4.0 / self.dt)):
            self.advance("GRASP", feedback=True)
            left, right = self.forces()
            in_range = min(left, right) >= MIN_FORCE and max(left, right) <= MAX_FORCE * 2.0
            stable = stable + 1 if in_range else 0
            if stable * self.dt >= 0.08:
                break
        else:
            raise RuntimeError(f"双侧触觉未稳定达到抓取阈值 (L={left:.3f}N, R={right:.3f}N)")
        self.hold(0.3, "HOLD GRASP", feedback=True, allow_open=False)
        self.move_lift(LIFT_HEIGHT, "LIFT")
        self.hold(0.5, "HOLD UP", feedback=True, allow_open=False)

        z = self.data.flexvert_xpos[self.vertices, 2]
        mid_rise = float(z[self.num_vertices // 2]) - initial_mid_z
        peak_z = float(z.max())
        left, right = self.forces()
        print(f"[cycle {number}] 提起: mid_rise={mid_rise * 1000:.1f}mm  "
              f"peak_z={peak_z * 1000:.1f}mm  L={left:.3f}N R={right:.3f}N", flush=True)
        if mid_rise < 0.04 or peak_z < STAND_PEG_Z + 0.04 or min(left, right) < 0.05:
            raise RuntimeError("尼龙绳未稳定提起或已滑落")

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
            raise RuntimeError("松开后尼龙绳未落回支架")
        print(f"[cycle {number}] PASS: 尼龙绳抓取、提起、悬垂、放回、释放；无数值警告", flush=True)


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
    model = load_model()
    data = mujoco.MjData(model)
    display = None
    publisher = None
    try:
        if not args.headless:
            display = Display(model, data, renderer=args.renderer, backend=args.backend)
        if not args.no_ros2:
            from tactile_ros2 import TactileRos2Publisher
            publisher = TactileRos2Publisher(model, data, ROS2_TOPICS,
                                             node_name="rope_tactile_bridge")
        demo = RopeDemo(model, data, display)
        number = 0
        while cycles == 0 or number < cycles:
            number += 1
            demo.cycle(number)
        return 0
    except StopIteration:
        return 0
    except (RuntimeError, ValueError, ImportError) as error:
        print(f"rope demo: {error}", file=sys.stderr)
        return 1
    finally:
        if publisher is not None:
            publisher.stop()
        if display is not None:
            display.close()


if __name__ == "__main__":
    raise SystemExit(main())

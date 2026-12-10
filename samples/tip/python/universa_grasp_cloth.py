#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""UniSense 夹爪夹住二维 flexcomp 布边，提起、放回、松开。

    python samples/tip/python/universa_grasp_cloth.py
    python samples/tip/python/universa_grasp_cloth.py --headless --cycles 1
    python samples/tip/python/universa_grasp_cloth.py --no-ros2

抓取仅依靠接触摩擦，没有 pin/weld 或运行时绑定。GUI 默认循环演示，每轮结束后
重置场景以便再次抓取同一布边；headless 默认运行一轮并验证提起与释放。
默认打开 3D 窗口并发布左右两路 ROS2 触觉图像（可通过 --no-ros2 关闭）。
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
SCENE = REPO_ROOT / "samples/tip/scene/universa_grasp_cloth.xml"
PLUGIN = REPO_ROOT / "lib/libtip_tactile_universa.so"
ROWS, COLS = 10, 8
GRIP_MAX = 245.0
TARGET_FORCE = 0.15  # N per pad; tactile feedback remains active during lifting/lowering.
MIN_FORCE, MAX_FORCE = 0.08, 0.5
LIFT_HEIGHT, LIFT_SPEED = 0.12, 0.1  # m, m/s
TABLE_HEIGHT = 0.15
DRAW_EVERY = 15
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_54", "right_finger_tactile", ROWS, COLS),
    ("/observation/left_hand/tactile_54", "left_finger_tactile", ROWS, COLS),
]


def load_model():
    # Choose before compilation: current MuJoCo rejects implicitfast with flex
    # elasticity, while older parsers do not recognize discrete at all.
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
    print(f"[cloth] MuJoCo {mujoco.__version__}: integrator={integrator}", flush=True)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Display(TactileViewer):
    def __init__(self, model, data, renderer="filament", backend="opengl"):
        super().__init__(
            model,
            data,
            renderer=renderer,
            backend=backend,
            title="Universa grasp cloth",
            lookat=(0.02, 0, 0.20),
            distance=0.55,
            azimuth=135,
            elevation=-25,
            model_path=SCENE,
        )


class ClothDemo:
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
        cloth = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX, "cloth")
        if cloth < 0 or int(model.flex_dim[cloth]) != 2:
            raise ValueError("cloth 必须是二维 flex")
        start = int(model.flex_vertadr[cloth])
        self.vertices = slice(start, start + int(model.flex_vertnum[cloth]))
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
        # Low-pass filter discrete flex vertex contact spikes before feeding the loop.
        self.filtered_min_force = 0.92 * self.filtered_min_force + 0.08 * raw_min
        min_f = self.filtered_min_force
        if min_f < 0.02:
            delta = 150.0 * self.dt
            self.grip = float(np.clip(self.grip + delta, 0.0, GRIP_MAX))
        elif min_f < TARGET_FORCE:
            delta = np.clip(250.0 * (TARGET_FORCE - min_f) * self.dt, 0.0, 60.0 * self.dt)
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
        # Reset only between completed demonstrations, never while grasping/lifting.
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.grip = 0.0
        self.filtered_min_force = 0.0
        self.wall_start = time.monotonic()
        self.hold(0.3, "SETTLE")
        initial_z = float(self.data.flexvert_xpos[self.vertices, 2].mean())

        stable = 0
        for _ in range(round(4.0 / self.dt)):
            self.advance("GRASP", feedback=True)
            left, right = self.forces()
            in_range = min(left, right) >= MIN_FORCE and max(left, right) <= MAX_FORCE
            stable = stable + 1 if in_range else 0
            if stable * self.dt >= 0.08:
                break
        else:
            raise RuntimeError("双侧触觉未稳定达到抓取阈值，停止提起")
        self.hold(0.3, "HOLD GRASP", feedback=True, allow_open=False)
        self.move_lift(LIFT_HEIGHT, "LIFT")
        self.hold(0.5, "HOLD UP", feedback=True, allow_open=False)

        z = self.data.flexvert_xpos[self.vertices, 2]
        rise = float(z.mean()) - initial_z
        clearance = float(z.min()) - TABLE_HEIGHT
        left, right = self.forces()
        print(f"[cycle {number}] 提起: mean_rise={rise * 1000:.1f}mm  "
              f"table_clearance={clearance * 1000:.1f}mm  L={left:.3f}N R={right:.3f}N",
              flush=True)
        if rise < 0.04 or clearance < 0.005 or min(left, right) < 0.02:
            raise RuntimeError("布料未稳定离开台面或已滑落")

        self.move_lift(0.0, "LOWER")
        self.hold(0.3, "HOLD DOWN", feedback=True)
        while self.grip > 0.0:
            self.grip = max(0.0, self.grip - 150.0 * self.dt)
            self.data.ctrl[self.grip_act] = self.grip
            self.advance("RELEASE")
        self.hold(0.5, "RELEASED")
        if max(self.forces()) > 0.01:
            raise RuntimeError("松开后仍有触觉接触力")
        released_z = float(self.data.flexvert_xpos[self.vertices, 2].mean())
        if released_z > initial_z + 0.02:
            raise RuntimeError("松开后布料未落回台面")
        print(f"[cycle {number}] PASS: 抓取、提起、放回、释放；无数值警告", flush=True)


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
                                             node_name="cloth_tactile_bridge")
        demo = ClothDemo(model, data, display)
        number = 0
        while cycles == 0 or number < cycles:
            number += 1
            demo.cycle(number)
        return 0
    except StopIteration:
        return 0
    except (RuntimeError, ValueError, ImportError) as error:
        print(f"cloth demo: {error}", file=sys.stderr)
        return 1
    finally:
        if publisher is not None:
            publisher.stop()
        if display is not None:
            display.close()


if __name__ == "__main__":
    raise SystemExit(main())

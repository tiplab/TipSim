#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""工业取放演示: UR5e + Universa触觉夹爪.

UR5e 依次从盒子A抓取钢球/钢块, 放到盒子B, 全程打开 3D 窗口, 同时把左右硅胶垫触觉数据发布到
ROS2(用 octopus-host 查看触觉可视化, 见仓库 README)。
仿真主循环完全用 MuJoCo 原生 Python API(mujoco.MjModel/MjData/mj_step)驱动; 触觉数据是
"tip.tactile.universa" 插件传感器(见 scene/universa_pick_and_place.xml 里的 <plugin>)
写到的普通 mjData.sensordata, 跟读任何 MuJoCo 传感器一样直接按 sensor_adr/sensor_dim 切片,
不需要任何专用的读数据扩展模块。
默认使用 MuJoCo 3.16.0 的 Studio 原生窗口，以 Filament + Vulkan 渲染。

用法:
    python universa_pick_and_place.py
    python universa_pick_and_place.py --backend opengl
    python universa_pick_and_place.py --renderer classic
    python universa_pick_and_place.py --headless --no-ros2
"""
import argparse
import os
import sys
import time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "samples", "common"))

SCENE = os.path.join(HERE, "..", "scene", "universa_pick_and_place.xml")
PLUGIN = os.path.join(REPO_ROOT, "lib", "libtip_tactile_universa.so")
ROWS, COLS = 10, 8

# 两指分别对应右/左手的拇指指尖通道(跟目标系统命名一致)。
ROS2_TOPICS = [
    ("/observation/right_hand/tactile_54", "right_finger_tactile", ROWS, COLS),
    ("/observation/left_hand/tactile_54", "left_finger_tactile", ROWS, COLS),
]

ARM_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")
ARM_ACT = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")

# 抓取顺序(物体body, 抓取力N). 薯片薄, 力小些
OBJECTS = [("ball0", 10.0), ("block0", 10.0), ("ball1", 10.0),
           ("block1", 10.0)]

TABLE_Z = 0.40                 # 台面世界 z
SAFE_Z = 0.54                  # 过渡时 pinch 高度
DROP_Z = 0.45                  # 盒B上方松开高度
BOXB_XY = (0.45, 0.24)         # 盒B中心
R_DOWN = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=float)  # 夹爪竖直朝下

# 夹爪朝下闭合时, 两垫夹持中心在 pinch 正下方约 23mm(实测). 令 pinch 高于物心此值,
# 使闭合后夹持中心正落在物体中心(水平已对齐, 只需补这个竖直偏置)
GRASP_LIFT = 0.043

# ---- 运动平滑 (关节空间 smoothstep 插值: 匀速缓入缓出, 消除到位处长时间蠕动) ----
JOINT_SPEED = 0.0016           # 关节设定点每步推进上限 (rad/step) ≈ 1.6 rad/s 峰值
MOVE_MIN_STEPS = 240           # 单段最少步 (短距也不至于过快)
MOVE_MAX_STEPS = 3000          # 单段最多步


CARRY_SPEED_SCALE = 3.0
SETTLE_MOVE = 500              # 每段末尾稳定步数上限 (到位且静止即提前结束)
ARM_VSTOP = 0.02               # 判定"已静止"的关节速度阈 (rad/s)
ARM_POS_TOL = 0.004            # 末尾到位容差 (rad), 保证下一段(尤其下降)从准确位姿出发
GRIP_TARGET_EPS = 0.3
GRIP_STEP = 0.1               # 闭合每步增量 (0-255)
GRIP_MAX = 255.0
MIN_GRIP = 10.0              # 力判定前至少真正闭合到此(越过下降穿透瞬态)
SETTLE_HOLD = 300


def enable_gravcomp(m):
    """对机械臂+夹爪链上的所有 body 打开重力补偿, 使位置伺服精确到位(消除下垂), 物品仍正常受重力."""
    base_id = m.body("base").id
    for i in range(m.nbody):
        j = i
        while j > 0:
            if j == base_id:
                m.body_gravcomp[i] = 1.0
                break
            j = m.body_parentid[j]


def ids(m):
    d = {}
    d["arm_q"] = [m.jnt_qposadr[m.joint(n).id] for n in ARM_JOINTS]
    d["arm_dof"] = [m.jnt_dofadr[m.joint(n).id] for n in ARM_JOINTS]
    d["arm_act"] = [m.actuator(n).id for n in ARM_ACT]
    d["grip_act"] = m.actuator("fingers_actuator").id
    d["pinch"] = m.site("pinch").id
    d["rsil"] = m.geom("right_finger_silicone").id
    d["lsil"] = m.geom("left_finger_silicone").id
    d["tactile_l"] = m.sensor("left_finger_tactile").adr[0]
    d["tactile_r"] = m.sensor("right_finger_tactile").adr[0]
    return d


def solve_ik(m, ikd, I, target_pos, R_des, q_seed_full, iters=120):
    """DLS IK: 求让 pinch 位到 target_pos 且姿态=R_des 的 6 臂关节角. 只动臂关节, 返回角度数组."""
    ikd.qpos[:] = q_seed_full
    jacp = np.zeros((3, m.nv))
    jacr = np.zeros((3, m.nv))
    quat = np.zeros(4)
    aa = np.zeros(3)
    dof = I["arm_dof"]
    qadr = I["arm_q"]
    for _ in range(iters):
        mujoco.mj_forward(m, ikd)
        p = ikd.site_xpos[I["pinch"]]
        R = ikd.site_xmat[I["pinch"]].reshape(3, 3)
        perr = target_pos - p
        Rerr = R_des @ R.T
        mujoco.mju_mat2Quat(quat, Rerr.flatten())
        mujoco.mju_quat2Vel(aa, quat, 1.0)
        err = np.concatenate([perr, aa])
        if np.linalg.norm(perr) < 8e-4 and np.linalg.norm(aa) < 8e-3:
            break
        mujoco.mj_jacSite(m, ikd, jacp, jacr, I["pinch"])
        J = np.vstack([jacp[:, dof], jacr[:, dof]])       # 6x6
        lam = 0.15
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        dq = np.clip(dq, -0.3, 0.3)
        for k, a in enumerate(qadr):
            ikd.qpos[a] += dq[k]
    return np.array([ikd.qpos[a] for a in qadr]), float(np.linalg.norm(perr))


class Display:
    """在仿真主线程中渲染, 避免 Studio 后台 mj_forward 并发调用触觉插件。"""

    def __init__(self, m, d, renderer="filament", backend="vulkan", headless=False):
        self.m, self.d = m, d
        self.renderer = renderer
        self.viewer = None
        self._sim_endpoint = None
        self._messages = None
        if headless:
            return
        if renderer == "classic":
            from mujoco import viewer as classic_viewer
            self.viewer = classic_viewer.launch_passive(
                m, d, show_left_ui=False, show_right_ui=False)
        else:
            try:
                from mujoco.experimental.studio import (
                    launch_thread, messages, native_viewer, viewer_app, viewer_protocol)
            except ImportError as exc:
                raise RuntimeError(
                    "Filament 需要包含 Studio 扩展的 MuJoCo 3.16.0; "
                    "请使用 Dexterous_hand 环境，或指定 --renderer classic。") from exc
            config = viewer_protocol.ViewerConfig(
                title="Universa pick and place — Filament", gfx=backend,
                width=1200, height=900)
            app_config = viewer_app.ViewerAppConfig(
                show_options=False, show_inspector=False, show_status_bar=False)
            endpoint, self._sim_endpoint = launch_thread.make_thread_endpoints()
            self._messages = messages
            try:
                self.viewer = native_viewer.NativeViewer(
                    config, endpoint, model=m,
                    plugins=[viewer_app.ViewerApp(app_config)])
                # NativeViewer 默认创建模型副本; 此处直接渲染本线程的仿真数据。
                # 不启动 Studio 的后台循环, 不发送会触发 mj_forward 的状态快照。
                self.viewer.model, self.viewer.data = m, d
                self.viewer.model_path = SCENE
                self.update()
            except BaseException:
                self.close()
                raise
        print(f"[render] MuJoCo={mujoco.__version__} renderer={renderer}"
              + (f" backend={backend}" if renderer == "filament" else ""))

    def update(self):
        if self.viewer is None or not self.viewer.is_running():
            return
        if self.renderer == "filament":
            if self.viewer.prepare_next_frame():
                self.viewer.dispatch(self._messages.UpdateEvent())
                self.viewer.dispatch(self._messages.BuildGuiEvent())
                self.viewer.sync()
                # 自动取放由 Robot 控制, 不接受 Studio 的模型替换/重置消息。
                self._sim_endpoint.get_viewer_events()
                self._sim_endpoint.get_viewer_snapshots()
        else:
            self.viewer.sync()

    def alive(self):
        return self.viewer is None or self.viewer.is_running()

    def close(self):
        if self.viewer is not None:
            # Filament 必须在创建它的主线程中销毁。
            self.viewer.close()
            if self.renderer == "classic":
                # 3.16 的 classic close 仅请求退出; 等待其 Simulate 弱引用释放,
                # 避免 Python 解释器退出时后台 GLFW 渲染线程仍在销毁资源。
                deadline = time.monotonic() + 5.0
                while self.viewer._sim() is not None:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("classic 渲染线程未能在 5 秒内退出")
                    time.sleep(0.01)
        if self._sim_endpoint is not None:
            self._sim_endpoint.close()


class Robot:
    def __init__(self, m, d, I, disp):
        self.m, self.d, self.I, self.disp = m, d, I, disp
        self.ikd = mujoco.MjData(m)
        self.grip = 0.0

    def tactile(self):
        d, I = self.d, self.I
        gl = d.sensordata[I["tactile_l"]:I["tactile_l"] + ROWS * COLS].reshape(ROWS, COLS)
        gr = d.sensordata[I["tactile_r"]:I["tactile_r"] + ROWS * COLS].reshape(ROWS, COLS)
        return gl, gr

    def step(self, phase, draw_every=15, k=[0]):
        m, d, I = self.m, self.d, self.I
        d.ctrl[I["grip_act"]] = self.grip
        mujoco.mj_step(m, d)
        k[0] += 1
        if k[0] % draw_every == 0:
            self.disp.update()
        return self.disp.alive()

    def set_arm_target(self, q):
        for a, qa in zip(self.I["arm_act"], q):
            self.d.ctrl[a] = qa

    def move_to(self, pos, R_des, phase, speed_scale=1.0):
        """IK 求目标关节角, 然后在关节空间用 smoothstep 缓入缓出插值推进设定点,
        使运动匀速平滑、无到位处长时间蠕动; 末尾短暂稳定到静止。speed_scale>1 把这一段的步数
        等比拉长(更慢), 用于抓着轻物体做长距离搬运时(见 CARRY_SPEED_SCALE)压低惯性滑移。"""
        q0 = np.array([self.d.qpos[a] for a in self.I["arm_q"]])
        qg, _ = solve_ik(self.m, self.ikd, self.I, np.asarray(pos, float),
                         R_des, self.d.qpos.copy())
        dq = qg - q0
        n = int(np.clip(np.max(np.abs(dq)) / JOINT_SPEED, MOVE_MIN_STEPS, MOVE_MAX_STEPS) * speed_scale)
        for i in range(1, n + 1):
            t = i / n
            s = t * t * (3.0 - 2.0 * t)          # smoothstep: 起止速度为零, 无冲击
            self.set_arm_target(q0 + s * dq)
            if not self.step(phase):
                return False
        # 到达终点设定点后稳定: 到位(误差小)且静止即提前结束(消除伺服滞后, 保证下段从准确位姿出发)
        self.set_arm_target(qg)
        for _ in range(SETTLE_MOVE):
            if not self.step(phase):
                return False
            cur = np.array([self.d.qpos[a] for a in self.I["arm_q"]])
            if (np.max(np.abs(cur - qg)) < ARM_POS_TOL
                    and np.max(np.abs(self.d.qvel[self.I["arm_dof"]])) < ARM_VSTOP):
                break
        return True

    def set_grip(self, val, phase, hold=200):
        self.grip = val
        for _ in range(hold):
            if not self.step(phase):
                return False
        return True

    def on_grip_hold(self):
        """闭合循环结束、稳定等待开始前的观测回调，不执行物理步进。"""

    def force_close(self, target, phase):
        """单调合拢: 先真正闭合到 MIN_GRIP(越过下降穿透瞬态), 再继续到触觉合力达目标, 然后保持."""
        self.grip = 0.0
        f = 0.0
        for i in range(6000):
            gl, gr = self.tactile()
            f = float(gl.sum() + gr.sum())
            if self.grip >= MIN_GRIP and ((gl.sum() >= target/2 and gr.sum() >= target/2) or self.grip >= GRIP_MAX):
                break
            self.grip = min(self.grip + GRIP_STEP, GRIP_MAX)
            if not self.step(phase):
                return False, f
        self.on_grip_hold()
        for _ in range(SETTLE_HOLD):
            if not self.step(phase):
                return False, f
        return True, float(sum(x.sum() for x in self.tactile()))


def pick_place(m, d, I, disp):
    rob = Robot(m, d, I, disp)
    # 1) 让物品在盒A中落稳
    rob.grip = 0.0
    for _ in range(1500):
        if not rob.step("settling objects in box A"):
            return
    placed = 0
    slots = [(-0.06, -0.06), (0.0, -0.06), (0.06, -0.06),
             (-0.06, 0.06), (0.0, 0.06), (0.06, 0.06)]
    for idx, (name, fN) in enumerate(OBJECTS):
        op = d.body(name).xpos.copy()
        tag = "%s (%d/%d)" % (name, idx + 1, len(OBJECTS))
        # 2) 移到物体上方
        if not rob.move_to([op[0] + 0.005, op[1] - 0.005, SAFE_Z], R_DOWN, "APPROACH " + tag):
            break
        # 3) 张开并下降到抓取高度
        rob.grip = 0.0
        op = d.body(name).xpos.copy()
        gz = max(op[2] + GRASP_LIFT, TABLE_Z + 0.018)
        if not rob.move_to([op[0] + 0.005, op[1] - 0.006, gz], R_DOWN, "DESCEND " + tag):
            break
        # 4) 力闭合抓取
        ok, f = rob.force_close(fN, "GRASP " + tag)
        if not ok:
            break
        # 5) 抬起
        if not rob.move_to([op[0] + 0.005, op[1] - 0.005, SAFE_Z], R_DOWN, "LIFT " + tag):
            break
        # 6) 移到盒B上方对应格
        sx, sy = slots[idx]
        if not rob.move_to([BOXB_XY[0] + sx, BOXB_XY[1] + sy, SAFE_Z], R_DOWN, "CARRY " + tag,
                           speed_scale=CARRY_SPEED_SCALE):
            break
        # 7) 下降并松开
        if not rob.move_to([BOXB_XY[0] + sx, BOXB_XY[1] + sy, DROP_Z], R_DOWN, "PLACE " + tag):
            break
        if not rob.set_grip(0.0, "RELEASE " + tag, hold=400):
            break
        # 8) 抬起回到过渡高度
        if not rob.move_to([BOXB_XY[0] + sx, BOXB_XY[1] + sy, SAFE_Z], R_DOWN, "RETRACT " + tag):
            break
        # 判定是否落进盒B
        fp = d.body(name).xpos
        if abs(fp[0] - BOXB_XY[0]) < 0.12 and abs(fp[1] - BOXB_XY[1]) < 0.12 and fp[2] < 0.55:
            placed += 1
        print("[%d/%d] %-7s grasp_force=%.1fN -> now at (%.2f,%.2f,%.2f)"
              % (idx + 1, len(OBJECTS), name, f, fp[0], fp[1], fp[2]))
    # 结束: 保持画面
    for _ in range(2000):
        if not rob.step("DONE"):
            break
    print("\nplaced %d/%d objects into box B" % (placed, len(OBJECTS)))
    return placed


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--renderer", choices=("filament", "classic"), default="filament")
    parser.add_argument("--backend", choices=("vulkan", "opengl"), default="opengl",
                        help="Filament 图形后端，默认 opengl")
    parser.add_argument("--headless", action="store_true", help="不创建渲染窗口")
    parser.add_argument("--no-ros2", action="store_true", help="不发布 ROS2 触觉数据")
    args = parser.parse_args()
    mujoco.mj_loadPluginLibrary(PLUGIN)
    m = mujoco.MjModel.from_xml_path(SCENE)
    enable_gravcomp(m)
    d = mujoco.MjData(m)
    I = ids(m)
    mujoco.mj_forward(m, d)
    disp, ros2_pub = None, None
    try:
        disp = Display(m, d, args.renderer, args.backend, args.headless)
        if not args.no_ros2:
            from tactile_ros2 import TactileRos2Publisher
            ros2_pub = TactileRos2Publisher(m, d, ROS2_TOPICS)
        pick_place(m, d, I, disp)
    except KeyboardInterrupt:
        print("\n停止取放。")
    finally:
        try:
            if disp is not None:
                disp.close()
        finally:
            if ros2_pub is not None:
                ros2_pub.stop()


if __name__ == "__main__":
    main()

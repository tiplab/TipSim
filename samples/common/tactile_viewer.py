#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""共用的 3D 渲染窗口封装，支持 MuJoCo Studio (Filament) 与 Classic 双后端。"""

import threading
import time

import mujoco


def add_renderer_args(parser):
    parser.add_argument(
        "--renderer",
        choices=("filament", "classic"),
        default="filament",
        help="3D 渲染后端：filament (MuJoCo Studio, 默认) 或 classic",
    )
    parser.add_argument(
        "--backend",
        choices=("vulkan", "opengl"),
        default="opengl",
        help="Filament 图形后端，默认 opengl",
    )


class TactileViewer:
    """在仿真主线程中渲染 3D 场景，避免 Studio 后台 mj_forward 并发调用触觉插件。"""

    def __init__(
        self,
        model,
        data,
        *,
        renderer="filament",
        backend="opengl",
        title="MuJoCo Tactile Sim",
        lookat=None,
        distance=None,
        azimuth=None,
        elevation=None,
        model_path=None,
        headless=False,
    ):
        self.model = model
        self.data = data
        self.renderer = renderer
        self.viewer = None
        self._sim_endpoint = None
        self._messages = None
        self.viewer_threads = []
        if headless:
            return

        if renderer == "classic":
            from mujoco import viewer as classic_viewer

            before = set(threading.enumerate())
            self.viewer = classic_viewer.launch_passive(
                model, data, show_left_ui=False, show_right_ui=False
            )
            self.viewer_threads = [
                t for t in threading.enumerate() if t not in before
            ]
            if any(v is not None for v in (lookat, distance, azimuth, elevation)):
                with self.viewer.lock():
                    if lookat is not None:
                        self.viewer.cam.lookat[:] = lookat
                    if distance is not None:
                        self.viewer.cam.distance = distance
                    if azimuth is not None:
                        self.viewer.cam.azimuth = azimuth
                    if elevation is not None:
                        self.viewer.cam.elevation = elevation
        else:
            try:
                from mujoco.experimental.studio import (
                    launch_thread,
                    messages,
                    native_viewer,
                    viewer_app,
                    viewer_protocol,
                )
            except ImportError as exc:
                raise RuntimeError(
                    "Filament 需要包含 Studio 扩展的 MuJoCo（可使用 Dexterous_hand 环境），"
                    "或指定 --renderer classic。"
                ) from exc
            endpoint, self._sim_endpoint = launch_thread.make_thread_endpoints()
            self._messages = messages
            config = viewer_protocol.ViewerConfig(
                title=f"{title} — Filament",
                gfx=backend,
                width=1200,
                height=900,
            )
            app_config = viewer_app.ViewerAppConfig(
                show_options=False, show_inspector=False, show_status_bar=False
            )
            try:
                mujoco.mj_forward(model, data)
                self.viewer = native_viewer.NativeViewer(
                    config,
                    endpoint,
                    model=model,
                    plugins=[viewer_app.ViewerApp(app_config)],
                )
                self.viewer.model, self.viewer.data = model, data
                if model_path is not None:
                    self.viewer.model_path = str(model_path)
                if any(v is not None for v in (lookat, distance, azimuth, elevation)):
                    camera = self.viewer.camera
                    if lookat is not None:
                        camera.lookat[:] = lookat
                    if distance is not None:
                        camera.distance = distance
                    if azimuth is not None:
                        camera.azimuth = azimuth
                    if elevation is not None:
                        camera.elevation = elevation
                self.update()
            except BaseException:
                self.close()
                raise
        print(
            f"[render] MuJoCo={mujoco.__version__} renderer={renderer}"
            + (f" backend={backend}" if renderer == "filament" else ""),
            flush=True,
        )

    def alive(self):
        return self.viewer is None or self.viewer.is_running()

    def update(self):
        if self.viewer is None:
            return
        if not self.viewer.is_running():
            raise StopIteration
        if self.renderer == "filament":
            if self.viewer.prepare_next_frame():
                self.viewer.dispatch(self._messages.UpdateEvent())
                self.viewer.dispatch(self._messages.BuildGuiEvent())
                self.viewer.sync()
                self._sim_endpoint.get_viewer_events()
                self._sim_endpoint.get_viewer_snapshots()
        else:
            self.viewer.sync()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            if self.renderer == "classic":
                for thread in self.viewer_threads:
                    thread.join(timeout=5.0)
                if hasattr(self.viewer, "_sim"):
                    deadline = time.monotonic() + 5.0
                    while self.viewer._sim() is not None:
                        if time.monotonic() >= deadline:
                            break
                        time.sleep(0.01)
            self.viewer = None
        if self._sim_endpoint is not None:
            self._sim_endpoint.close()
            self._sim_endpoint = None

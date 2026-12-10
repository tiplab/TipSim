#pragma once

#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#ifdef TIP_HAS_FILAMENT
#ifndef GLFW_EXPOSE_NATIVE_X11
#define GLFW_EXPOSE_NATIVE_X11
#endif
#include <GLFW/glfw3native.h>
#include "filament_renderer.h"
#ifdef None
#undef None
#endif
#ifdef Success
#undef Success
#endif
#ifdef Status
#undef Status
#endif
#ifdef Bool
#undef Bool
#endif
#endif

namespace tip
{
    struct RenderConfig
    {
#ifdef TIP_HAS_FILAMENT
        bool use_filament = true;
#else
        bool use_filament = false;
#endif
        bool vulkan = true;

        bool TryParseArg(int& i, int argc, char** argv)
        {
            const std::string arg = argv[i];
            if (arg == "--renderer") {
                if (i + 1 >= argc) throw std::invalid_argument("--renderer 缺少参数");
                const std::string renderer = argv[++i];
                if (renderer != "filament" && renderer != "classic") {
                    throw std::invalid_argument("renderer 必须为 filament 或 classic");
                }
                use_filament = (renderer == "filament");
                return true;
            }
            if (arg == "--backend") {
                if (i + 1 >= argc) throw std::invalid_argument("--backend 缺少参数");
                const std::string backend = argv[++i];
                if (backend != "vulkan" && backend != "opengl") {
                    throw std::invalid_argument("backend 必须为 vulkan 或 opengl");
                }
                vulkan = (backend == "vulkan");
                return true;
            }
            return false;
        }

        void Validate() const
        {
#ifndef TIP_HAS_FILAMENT
            if (use_filament) {
                throw std::runtime_error("请先配置 TIP_MUJOCO_FILAMENT_BUILD_DIR 并重新编译此示例");
            }
#else
            if (use_filament && mj_version() != 3012000) {
                throw std::runtime_error("Filament scene bridge requires MuJoCo 3.12.0");
            }
#endif
        }
    };

    class SampleRenderer
    {
    public:
        static void PrepareWindowHints(const RenderConfig& cfg)
        {
            if (cfg.use_filament) {
                glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
            }
        }

        void Init(const mjModel* model, GLFWwindow* window, const RenderConfig& cfg)
        {
            use_filament_ = cfg.use_filament;
#ifdef TIP_HAS_FILAMENT
            if (use_filament_) {
                void* native_window = reinterpret_cast<void*>(
                    static_cast<std::uintptr_t>(glfwGetX11Window(window)));
                filament_ = std::make_unique<FilamentRenderer>(model, native_window, cfg.vulkan);
                return;
            }
#endif
            glfwMakeContextCurrent(window);
            glfwSwapInterval(1);
            mjr_defaultContext(&con_);
            mjr_makeContext(model, &con_, mjFONTSCALE_150);
            context_ready_ = true;
            std::printf("[render] MuJoCo=%s renderer=classic backend=opengl\n", mj_versionString());
            std::fflush(stdout);
        }

        void Render(GLFWwindow* window, mjvScene& scene,
                    const char* overlay_top = nullptr, const char* overlay_bot = nullptr)
        {
            mjrRect viewport = { 0, 0, 0, 0 };
            glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
            if (viewport.width == 0 || viewport.height == 0) {
                glfwPollEvents();
                return;
            }
#ifdef TIP_HAS_FILAMENT
            if (use_filament_) {
                filament_->Render(scene, viewport);
                glfwPollEvents();
                return;
            }
#endif
            mjr_render(viewport, &scene, &con_);
            if (overlay_top || overlay_bot) {
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, overlay_top, overlay_bot, &con_);
            }
            glfwSwapBuffers(window);
            glfwPollEvents();
        }

        void Cleanup()
        {
#ifdef TIP_HAS_FILAMENT
            filament_.reset();
#endif
            if (context_ready_) {
                mjr_freeContext(&con_);
                context_ready_ = false;
            }
        }

        bool IsFilament() const { return use_filament_; }

    private:
        bool use_filament_ = false;
        bool context_ready_ = false;
        mjrContext con_{};
#ifdef TIP_HAS_FILAMENT
        std::unique_ptr<FilamentRenderer> filament_;
#endif
    };
}

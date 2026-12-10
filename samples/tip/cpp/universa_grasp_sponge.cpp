// UniSense 夹爪抓取白色桌子上的海绵块，提起后在盘子上往复擦拭，再放回桌面并松开；与 Python 版共用场景和触觉反馈控制。
// GUI 默认循环演示，每轮完成后重置场景；--headless 默认验证一轮，不依赖显示器。
// 用法: ./build/universa_grasp_sponge [--headless] [--cycles N] [--ros2]
// TIP_UNIVERSA_PLUGIN 可覆盖插件路径。

#include "tactile_ros2.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <GLFW/glfw3.h>
#include <iterator>
#include <memory>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "filament_viewer.h"

namespace
{
    mjModel    *g_model  = nullptr;
    mjData     *g_data   = nullptr;
    GLFWwindow *g_window = nullptr;
    mjvCamera   g_cam;
    mjvOption   g_opt;
    mjvScene    g_scn;
    tip::RenderConfig   g_render_cfg;
    tip::SampleRenderer g_renderer;

    bool   g_button_left = false, g_button_middle = false, g_button_right = false;
    double g_lastx = 0, g_lasty = 0;

    void MouseButton(GLFWwindow *window, int /*button*/, int /*act*/, int /*mods*/)
    {
        g_button_left   = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        g_button_middle = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
        g_button_right  = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        glfwGetCursorPos(window, &g_lastx, &g_lasty);
    }

    void MouseMove(GLFWwindow *window, double xpos, double ypos)
    {
        if (!g_button_left && !g_button_middle && !g_button_right) return;
        double dx = xpos - g_lastx, dy = ypos - g_lasty;
        g_lastx = xpos;
        g_lasty = ypos;
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        bool     mod_shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                             glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
        mjtMouse action;
        if (g_button_right) {
            action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
        }
        else if (g_button_left) {
            action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
        }
        else {
            action = mjMOUSE_ZOOM;
        }
#if mjVERSION_HEADER >= 3012000
        mjv_moveCamera(g_model, action, dx / height, dy / height, &g_cam);
#else
        mjv_moveCamera(g_model, action, dx / height, dy / height, &g_scn, &g_cam);
#endif
    }

    void Scroll(GLFWwindow * /*window*/, double /*xoffset*/, double yoffset)
    {
#if mjVERSION_HEADER >= 3012000
        mjv_moveCamera(g_model, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &g_cam);
#else
        mjv_moveCamera(g_model, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &g_scn, &g_cam);
#endif
    }

    void Render(const char *phase, double left, double right)
    {
        mjv_updateScene(g_model, g_data, &g_opt, nullptr, &g_cam, mjCAT_ALL, &g_scn);
        char status[128];
        std::snprintf(status, sizeof(status), "L=%.3f N  R=%.3f N", left, right);
        g_renderer.Render(g_window, g_scn, phase, status);
    }

    constexpr int    kRows = 10, kCols = 8, kNumTaxels = kRows * kCols;
    constexpr double kGripMax = 230.0, kTargetForce = 0.25;
    constexpr double kMinForce = 0.12, kMaxForce = 0.8;
    constexpr double kLiftHeight = 0.08, kLiftSpeed = 0.08, kTableTopZ = 0.750;
    constexpr double kMoveSpeed = 0.12, kPlateOffsetX = 0.22, kWipeLiftZ = 0.003;
    constexpr double kWipeAmpX = 0.028, kWipeAmpY = 0.012, kWipeSpeed = 0.09;
    constexpr int    kDrawEvery = 15;
    bool             g_headless = false;
    int              g_steps = 0;
    int              g_grip_act, g_lift_act, g_move_x_act, g_move_y_act, g_left_adr, g_right_adr, g_vert_adr, g_num_vertices;
    double           g_grip = 0.0;
    std::chrono::steady_clock::time_point g_wall_start;

    struct WindowClosed {};

    mjModel *CompileSpongeModel(mjSpec *spec, const mjVFS *vfs, char *error, int error_size)
    {
        if (!spec) return nullptr;
#if mjVERSION_HEADER >= 3013000
        spec->option.integrator = mjINT_DISCRETE;
        const char *integrator = "discrete";
#else
        spec->option.integrator = mjINT_IMPLICITFAST;
        const char *integrator = "implicitfast";
#endif
        std::printf("[sponge] MuJoCo %s: integrator=%s\n", mj_versionString(), integrator);
        std::fflush(stdout);
        mjModel *model = mj_compile(spec, vfs);
        if (!model) std::snprintf(error, error_size, "%s", mjs_getError(spec));
        mj_deleteSpec(spec);
        return model;
    }

    mjModel *LoadSpongeModel(const std::string &path, char *error, int error_size)
    {
#if mjVERSION_HEADER >= 3013000
        return CompileSpongeModel(mj_parseXML(path.c_str(), nullptr, error, error_size),
                                  nullptr, error, error_size);
#else
        std::ifstream input(path);
        if (!input) {
            std::snprintf(error, error_size, "无法读取场景: %s", path.c_str());
            return nullptr;
        }
        std::string xml((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        const std::string integrator = "integrator=\"discrete\"";
        auto pos = xml.find(integrator);
        if (pos != std::string::npos) xml.replace(pos, integrator.size(), "integrator=\"implicitfast\"");
        const std::string asset_dirs = "meshdir=\"../assets\" texturedir=\"../assets\"";
        pos = xml.find(asset_dirs);
        if (pos != std::string::npos) {
            std::string assets_dir = std::string(TIP_REPO_ROOT) + "/samples/tip/assets";
            xml.replace(pos, asset_dirs.size(),
                        "meshdir=\"" + assets_dir + "\" texturedir=\"" + assets_dir + "\"");
        }
        mjVFS vfs;
        mj_defaultVFS(&vfs);
        if (mj_addBufferVFS(&vfs, "universa_grasp_sponge.xml", xml.data(), static_cast<int>(xml.size()))) {
            mj_deleteVFS(&vfs);
            std::snprintf(error, error_size, "无法创建场景 VFS");
            return nullptr;
        }
        mjModel *model = CompileSpongeModel(mj_parseXML(path.c_str(), &vfs, error, error_size),
                                            &vfs, error, error_size);
        mj_deleteVFS(&vfs);
        return model;
#endif
    }

    int RequireId(mjtObj type, const char *name)
    {
        int id = mj_name2id(g_model, type, name);
        if (id < 0) throw std::runtime_error(std::string("模型缺少: ") + name);
        return id;
    }

    void ResolveIndices()
    {
        g_grip_act = RequireId(mjOBJ_ACTUATOR, "fingers_actuator");
        g_lift_act = RequireId(mjOBJ_ACTUATOR, "lift_actuator");
        g_move_x_act = RequireId(mjOBJ_ACTUATOR, "move_x_actuator");
        g_move_y_act = RequireId(mjOBJ_ACTUATOR, "move_y_actuator");
        int left = RequireId(mjOBJ_SENSOR, "left_finger_tactile");
        int right = RequireId(mjOBJ_SENSOR, "right_finger_tactile");
        if (g_model->sensor_dim[left] != kNumTaxels || g_model->sensor_dim[right] != kNumTaxels)
            throw std::runtime_error("左右传感器必须各有 80 个触觉点");
        g_left_adr = g_model->sensor_adr[left];
        g_right_adr = g_model->sensor_adr[right];
        int sponge = RequireId(mjOBJ_FLEX, "sponge");
        if (g_model->flex_dim[sponge] != 3) throw std::runtime_error("sponge 必须是三维 flex");
        g_vert_adr = g_model->flex_vertadr[sponge];
        g_num_vertices = g_model->flex_vertnum[sponge];
    }

    double LeftForce() { return mju_sum(g_data->sensordata + g_left_adr, kNumTaxels); }
    double RightForce() { return mju_sum(g_data->sensordata + g_right_adr, kNumTaxels); }

    double MeanHeight()
    {
        double height = 0.0;
        for (int v = 0; v < g_num_vertices; ++v)
            height += g_data->flexvert_xpos[3 * (g_vert_adr + v) + 2];
        return height / g_num_vertices;
    }

    double MinHeight()
    {
        double height = g_data->flexvert_xpos[3 * g_vert_adr + 2];
        for (int v = 1; v < g_num_vertices; ++v)
            height = std::min(height, static_cast<double>(g_data->flexvert_xpos[3 * (g_vert_adr + v) + 2]));
        return height;
    }

    double MeanX()
    {
        double x = 0.0;
        for (int v = 0; v < g_num_vertices; ++v)
            x += g_data->flexvert_xpos[3 * (g_vert_adr + v)];
        return x / g_num_vertices;
    }

    double WidthX()
    {
        double min_x = g_data->flexvert_xpos[3 * g_vert_adr];
        double max_x = min_x;
        for (int v = 1; v < g_num_vertices; ++v) {
            double x = static_cast<double>(g_data->flexvert_xpos[3 * (g_vert_adr + v)]);
            min_x = std::min(min_x, x);
            max_x = std::max(max_x, x);
        }
        return max_x - min_x;
    }

    void Feedback(bool allow_open = true)
    {
        double dt = g_model->opt.timestep;
        double min_f = std::min(LeftForce(), RightForce());
        if (min_f < kTargetForce) {
            double delta = std::clamp(180.0 * (kTargetForce - min_f) * dt, 0.0, 90.0 * dt);
            g_grip = std::clamp(g_grip + delta, 0.0, kGripMax);
        }
        else if (allow_open && min_f > kMaxForce) {
            double delta = std::clamp(40.0 * (min_f - kMaxForce) * dt, 0.0, 20.0 * dt);
            g_grip = std::clamp(g_grip - delta, 0.0, kGripMax);
        }
        g_data->ctrl[g_grip_act] = g_grip;
    }

    void CheckFinite(const mjtNum *values, int count)
    {
        for (int i = 0; i < count; ++i)
            if (!std::isfinite(values[i])) throw std::runtime_error("仿真出现非有限值");
    }

    void Step(const char *phase, bool feedback = false, bool allow_open = true)
    {
        if (feedback) Feedback(allow_open);
        mj_step(g_model, g_data);
        if (++g_steps % kDrawEvery == 0) {
            CheckFinite(g_data->qpos, g_model->nq);
            CheckFinite(g_data->qvel, g_model->nv);
            CheckFinite(g_data->sensordata, g_model->nsensordata);
            CheckFinite(g_data->flexvert_xpos + 3 * g_vert_adr, 3 * g_num_vertices);
            for (int i = 0; i < mjNWARNING; ++i)
                if (g_data->warning[i].number) throw std::runtime_error("MuJoCo 数值警告");
            if (!g_headless) {
                if (glfwWindowShouldClose(g_window)) throw WindowClosed{};
                Render(phase, LeftForce(), RightForce());
                std::this_thread::sleep_until(g_wall_start + std::chrono::duration<double>(g_data->time));
            }
        }
    }

    void Hold(double duration, const char *phase, bool feedback = false, bool allow_open = true)
    {
        int steps = static_cast<int>(std::lround(duration / g_model->opt.timestep));
        for (int i = 0; i < steps; ++i) Step(phase, feedback, allow_open);
    }

    void MoveLift(double target, const char *phase)
    {
        double current = g_data->ctrl[g_lift_act];
        double increment = kLiftSpeed * g_model->opt.timestep;
        while (std::abs(target - current) > 1e-10) {
            current += std::clamp(target - current, -increment, increment);
            g_data->ctrl[g_lift_act] = current;
            Step(phase, true, false);
        }
    }

    void MoveXY(double target_x, double target_y, const char *phase, double speed = kMoveSpeed)
    {
        double cx = g_data->ctrl[g_move_x_act];
        double cy = g_data->ctrl[g_move_y_act];
        double max_step = speed * g_model->opt.timestep;
        while (std::abs(target_x - cx) > 1e-10 || std::abs(target_y - cy) > 1e-10) {
            double dx = target_x - cx, dy = target_y - cy;
            double dist = std::hypot(dx, dy);
            double step = std::min(dist, max_step);
            if (dist > 1e-12) {
                cx += dx / dist * step;
                cy += dy / dist * step;
            }
            g_data->ctrl[g_move_x_act] = cx;
            g_data->ctrl[g_move_y_act] = cy;
            Step(phase, true, false);
        }
    }

    void Cycle(int number)
    {
        mj_resetData(g_model, g_data);
        mj_forward(g_model, g_data);
        g_grip = 0.0;
        g_wall_start = std::chrono::steady_clock::now();
        Hold(0.4, "SETTLE");
        double initial_z = MeanHeight();
        double rest_width = WidthX();
        int stable = 0;
        int max_steps = static_cast<int>(std::lround(4.0 / g_model->opt.timestep));
        bool grasped = false;
        for (int i = 0; i < max_steps; ++i) {
            Step("GRASP", true, true);
            double left = LeftForce(), right = RightForce();
            bool in_range = std::min(left, right) >= kMinForce && std::max(left, right) <= kMaxForce * 1.5;
            stable = in_range ? stable + 1 : 0;
            if (stable * g_model->opt.timestep >= 0.08) {
                grasped = true;
                break;
            }
        }
        if (!grasped) throw std::runtime_error("双侧触觉未稳定达到抓取阈值，停止提起");
        Hold(0.3, "HOLD GRASP", true, false);
        double compressed_width = WidthX();
        MoveLift(kLiftHeight, "LIFT");
        Hold(0.5, "HOLD UP", true, false);
        double rise = MeanHeight() - initial_z;
        double clearance = MinHeight() - kTableTopZ;
        double left = LeftForce(), right = RightForce();
        double comp_pct = std::max(0.0, (rest_width - compressed_width) / std::max(rest_width, 1e-6) * 100.0);
        std::printf("[cycle %d] 提起: mean_rise=%.1fmm clearance=%.1fmm comp=%.1f%% L=%.3fN R=%.3fN\n",
                    number, rise * 1000.0, clearance * 1000.0, comp_pct, left, right);
        std::fflush(stdout);
        if (rise < 0.04 || clearance < 0.02 || std::min(left, right) < 0.05)
            throw std::runtime_error("海绵未稳定离开桌面或已滑落");

        MoveXY(kPlateOffsetX, 0.0, "MOVE TO PLATE");
        MoveLift(kWipeLiftZ, "LOWER TO PLATE");
        const double waypoints[][2] = {
            { kPlateOffsetX + kWipeAmpX,  kWipeAmpY },
            { kPlateOffsetX - kWipeAmpX,  kWipeAmpY },
            { kPlateOffsetX + kWipeAmpX, -kWipeAmpY },
            { kPlateOffsetX - kWipeAmpX, -kWipeAmpY },
            { kPlateOffsetX + kWipeAmpX,  0.0 },
            { kPlateOffsetX - kWipeAmpX,  0.0 },
            { kPlateOffsetX,              0.0 },
        };
        double min_wipe_x = 1e9, max_wipe_x = -1e9;
        for (const auto &wp : waypoints) {
            MoveXY(wp[0], wp[1], "WIPE PLATE", kWipeSpeed);
            Hold(0.08, "WIPE PLATE", true, false);
            double mx = MeanX();
            min_wipe_x = std::min(min_wipe_x, mx);
            max_wipe_x = std::max(max_wipe_x, mx);
        }
        double wipe_span = max_wipe_x - min_wipe_x;
        double wipe_l = LeftForce(), wipe_r = RightForce();
        std::printf("[cycle %d] 擦拭盘子: wipe_span=%.1fmm L=%.3fN R=%.3fN\n",
                    number, wipe_span * 1000.0, wipe_l, wipe_r);
        std::fflush(stdout);
        if (wipe_span < 0.03 || std::min(wipe_l, wipe_r) < 0.05)
            throw std::runtime_error("擦拭盘子过程中海绵滑落或移动幅度不足");

        MoveLift(kLiftHeight, "LIFT FROM PLATE");
        MoveXY(0.0, 0.0, "RETURN");
        MoveLift(0.0, "LOWER");
        Hold(0.3, "HOLD DOWN", true, false);
        while (g_grip > 0.0) {
            g_grip = std::max(0.0, g_grip - 150.0 * g_model->opt.timestep);
            g_data->ctrl[g_grip_act] = g_grip;
            Step("RELEASE");
        }
        Hold(0.5, "RELEASED");
        if (std::max(LeftForce(), RightForce()) > 0.02)
            throw std::runtime_error("松开后仍有触觉接触力");
        if (MeanHeight() > initial_z + 0.02)
            throw std::runtime_error("松开后海绵未落回桌面");
        std::printf("[cycle %d] PASS: 海绵抓取、擦拭盘子、放回、释放；无数值警告\n", number);
        std::fflush(stdout);
    }

    void InitViewer()
    {
        if (!glfwInit()) throw std::runtime_error("GLFW 初始化失败");
        tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
        g_window = glfwCreateWindow(1200, 900, "universa grasp sponge", nullptr, nullptr);
        if (!g_window) throw std::runtime_error("创建 GLFW 窗口失败");
        mjv_defaultCamera(&g_cam);
        mjv_defaultOption(&g_opt);
        mjv_defaultScene(&g_scn);
        mjv_makeScene(g_model, &g_scn, 4000);
        g_renderer.Init(g_model, g_window, g_render_cfg);
        g_cam.lookat[0] = 0.0;
        g_cam.lookat[1] = 0.0;
        g_cam.lookat[2] = 0.79;
        g_cam.distance = 0.65;
        g_cam.azimuth = 130;
        g_cam.elevation = -25;
        glfwSetMouseButtonCallback(g_window, MouseButton);
        glfwSetCursorPosCallback(g_window, MouseMove);
        glfwSetScrollCallback(g_window, Scroll);
    }

    void Cleanup()
    {
        if (g_window) {
            g_renderer.Cleanup();
            mjv_freeScene(&g_scn);
            glfwDestroyWindow(g_window);
        }
        if (!g_headless) glfwTerminate();
        if (g_data) mj_deleteData(g_data);
        if (g_model) mj_deleteModel(g_model);
    }
} // namespace

int main(int argc, char **argv)
{
    bool ros2 = false;
    int cycles = -1;
    std::unique_ptr<tip::TactileRos2Publisher> publisher;
    int result = EXIT_SUCCESS;
    try {
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            if (arg == "--headless") g_headless = true;
            else if (arg == "--ros2") ros2 = true;
            else if (arg == "--cycles" && i + 1 < argc) {
                std::string value = argv[++i];
                std::size_t consumed;
                cycles = std::stoi(value, &consumed);
                if (consumed != value.size() || cycles < 0) throw std::runtime_error("cycles 必须为非负整数");
            }
            else if (g_render_cfg.TryParseArg(i, argc, argv)) {}
            else if (arg == "--help" || arg == "-h") {
                std::printf("Usage: universa_grasp_sponge [--headless] [--cycles N] [--ros2] "
                            "[--renderer filament|classic] [--backend vulkan|opengl]\n"
                            "GUI 默认无限循环，每轮完成后重置；headless 默认验证一轮。\n");
                return EXIT_SUCCESS;
            }
            else throw std::runtime_error(std::string("未知参数或缺少值: ") + arg);
        }
        g_render_cfg.Validate();
        if (cycles < 0) cycles = g_headless ? 1 : 0;
        if (g_headless && cycles == 0) throw std::runtime_error("headless 必须指定有限的正轮数");
        const char *so_env = std::getenv("TIP_UNIVERSA_PLUGIN");
        std::string so_path = so_env ? so_env : std::string(TIP_LIB_DIR) + "/libtip_tactile_universa.so";
        mj_loadPluginLibrary(so_path.c_str());
        std::string model_path = std::string(TIP_REPO_ROOT) + "/samples/tip/scene/universa_grasp_sponge.xml";
        char error[1000] = "";
        g_model = LoadSpongeModel(model_path, error, sizeof(error));
        if (!g_model) throw std::runtime_error(std::string("模型加载失败: ") + error);
        g_data = mj_makeData(g_model);
        if (!g_data) throw std::runtime_error("创建 mjData 失败");
        ResolveIndices();
        if (!g_headless) InitViewer();
        if (ros2) {
            publisher = std::make_unique<tip::TactileRos2Publisher>(g_model, g_data,
                std::vector<tip::TactileTopic>{
                    { "/observation/right_hand/tactile_54", "right_finger_tactile", kRows, kCols },
                    { "/observation/left_hand/tactile_54", "left_finger_tactile", kRows, kCols }
                });
        }
        for (int number = 1; cycles == 0 || number <= cycles; ++number) Cycle(number);
    }
    catch (const WindowClosed &) {}
    catch (const std::exception &error) {
        std::fprintf(stderr, "sponge demo: %s\n", error.what());
        result = EXIT_FAILURE;
    }
    if (publisher) publisher->Stop();
    Cleanup();
    return result;
}

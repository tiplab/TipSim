// UniSense 夹爪抓取一维 flexcomp 柔性尼龙绳，两头初始搭挂在两侧支架上。
// GUI 默认循环演示，每轮完成后重置场景；--headless 默认验证一轮，不依赖显示器。
// 用法: ./build/universa_grasp_rope [--headless] [--cycles N] [--ros2] [--renderer filament|classic] [--backend vulkan|opengl]
// TIP_UNIVERSA_PLUGIN 可覆盖插件路径。

#include "tactile_ros2.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <GLFW/glfw3.h>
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
    constexpr double kGripMax = 245.0, kTargetForce = 0.25;
    constexpr double kMinForce = 0.12, kMaxForce = 0.8;
    constexpr double kLiftHeight = 0.11, kLiftSpeed = 0.08, kStandPegZ = 0.160;
    constexpr int    kDrawEvery = 15;
    bool             g_headless = false;
    int              g_steps = 0;
    int              g_grip_act = -1, g_lift_act = -1, g_left_adr = -1, g_right_adr = -1;
    int              g_vert_adr = 0, g_num_vertices = 0;
    double           g_grip = 0.0;
    double           g_filtered_min_force = 0.0;
    std::chrono::steady_clock::time_point g_wall_start;

    struct WindowClosed {};

    void ResolveIndices()
    {
        g_grip_act = mj_name2id(g_model, mjOBJ_ACTUATOR, "fingers_actuator");
        g_lift_act = mj_name2id(g_model, mjOBJ_ACTUATOR, "lift_actuator");
        int left_id = mj_name2id(g_model, mjOBJ_SENSOR, "left_finger_tactile");
        int right_id = mj_name2id(g_model, mjOBJ_SENSOR, "right_finger_tactile");
        if (g_grip_act < 0 || g_lift_act < 0 || left_id < 0 || right_id < 0)
            throw std::runtime_error("模型缺少必需的执行器或触觉传感器");
        if (g_model->sensor_dim[left_id] != kNumTaxels || g_model->sensor_dim[right_id] != kNumTaxels)
            throw std::runtime_error("触觉传感器必须为 80 点");
        g_left_adr = g_model->sensor_adr[left_id];
        g_right_adr = g_model->sensor_adr[right_id];
        int rope = mj_name2id(g_model, mjOBJ_FLEX, "rope");
        if (rope < 0 || g_model->flex_dim[rope] != 1)
            throw std::runtime_error("rope 必须是一维 flexcomp");
        g_vert_adr = g_model->flex_vertadr[rope];
        g_num_vertices = g_model->flex_vertnum[rope];
    }

    double LeftForce() { return mju_sum(g_data->sensordata + g_left_adr, kNumTaxels); }
    double RightForce() { return mju_sum(g_data->sensordata + g_right_adr, kNumTaxels); }

    double MeanHeight()
    {
        double sum = 0.0;
        for (int i = 0; i < g_num_vertices; ++i) sum += g_data->flexvert_xpos[3 * (g_vert_adr + i) + 2];
        return sum / static_cast<double>(g_num_vertices);
    }

    double MidHeight() { return g_data->flexvert_xpos[3 * (g_vert_adr + g_num_vertices / 2) + 2]; }

    double PeakHeight()
    {
        double peak = g_data->flexvert_xpos[3 * g_vert_adr + 2];
        for (int i = 1; i < g_num_vertices; ++i)
            peak = std::max(peak, static_cast<double>(g_data->flexvert_xpos[3 * (g_vert_adr + i) + 2]));
        return peak;
    }

    void CheckFinite()
    {
        for (int i = 0; i < g_model->nq; ++i)
            if (!std::isfinite(g_data->qpos[i])) throw std::runtime_error("qpos 出现非有限值");
        for (int i = 0; i < g_model->nv; ++i)
            if (!std::isfinite(g_data->qvel[i])) throw std::runtime_error("qvel 出现非有限值");
        for (int i = 0; i < g_model->nsensordata; ++i)
            if (!std::isfinite(g_data->sensordata[i])) throw std::runtime_error("sensordata 出现非有限值");
        for (int i = 0; i < 3 * g_num_vertices; ++i)
            if (!std::isfinite(g_data->flexvert_xpos[3 * g_vert_adr + i])) throw std::runtime_error("flexvert_xpos 出现非有限值");
        for (int i = 0; i < mjNWARNING; ++i)
            if (g_data->warning[i].number) throw std::runtime_error("MuJoCo 出现数值警告");
    }

    void Feedback(bool allow_open)
    {
        const double dt = g_model->opt.timestep;
        const double raw_min = std::min(LeftForce(), RightForce());
        g_filtered_min_force = 0.80 * g_filtered_min_force + 0.20 * raw_min;
        const double min_f = g_filtered_min_force;
        if (min_f < 0.02) {
            g_grip = std::clamp(g_grip + 90.0 * dt, 0.0, kGripMax);
        }
        else if (min_f < kTargetForce) {
            double delta = std::clamp(120.0 * (kTargetForce - min_f) * dt, 0.0, 40.0 * dt);
            g_grip = std::clamp(g_grip + delta, 0.0, kGripMax);
        }
        else if (allow_open && min_f > kMaxForce) {
            double delta = std::clamp(40.0 * (min_f - kMaxForce) * dt, 0.0, 20.0 * dt);
            g_grip = std::clamp(g_grip - delta, 0.0, kGripMax);
        }
        g_data->ctrl[g_grip_act] = g_grip;
    }

    void Step(const char *phase, bool feedback = false, bool allow_open = true)
    {
        if (feedback) Feedback(allow_open);
        mj_step(g_model, g_data);
        ++g_steps;
        if (g_steps % kDrawEvery == 0) {
            CheckFinite();
            if (!g_headless) {
                if (glfwWindowShouldClose(g_window)) throw WindowClosed();
                Render(phase, LeftForce(), RightForce());
                auto target = g_wall_start + std::chrono::duration<double>(g_data->time);
                auto now = std::chrono::steady_clock::now();
                if (target > now) std::this_thread::sleep_for(target - now);
            }
        }
    }

    void Hold(double duration, const char *phase, bool feedback = false, bool allow_open = true)
    {
        const int count = static_cast<int>(std::llround(duration / g_model->opt.timestep));
        for (int i = 0; i < count; ++i) Step(phase, feedback, allow_open);
    }

    void MoveLift(double target, const char *phase)
    {
        double current = g_data->ctrl[g_lift_act];
        const double step = kLiftSpeed * g_model->opt.timestep;
        while (std::abs(target - current) > 1e-10) {
            current += std::clamp(target - current, -step, step);
            g_data->ctrl[g_lift_act] = current;
            Step(phase, true, false);
        }
    }

    void Cycle(int number)
    {
        mj_resetData(g_model, g_data);
        mj_forward(g_model, g_data);
        g_grip = 0.0;
        g_filtered_min_force = 0.0;
        g_wall_start = std::chrono::steady_clock::now();
        Hold(0.5, "SETTLE");
        const double initial_mid_z = MidHeight();
        const double initial_z = MeanHeight();
        const int max_grasp = static_cast<int>(std::llround(4.0 / g_model->opt.timestep));
        int stable = 0;
        bool grasped = false;
        double left = 0.0, right = 0.0;
        for (int i = 0; i < max_grasp; ++i) {
            Step("GRASP", true);
            left = LeftForce();
            right = RightForce();
            bool in_range = std::min(left, right) >= kMinForce &&
                            std::max(left, right) <= kMaxForce * 2.0;
            stable = in_range ? stable + 1 : 0;
            if (stable * g_model->opt.timestep >= 0.08) {
                grasped = true;
                break;
            }
        }
        if (!grasped) {
            char msg[128];
            std::snprintf(msg, sizeof(msg), "双侧触觉未稳定达到抓取阈值 (L=%.3fN, R=%.3fN)", left, right);
            throw std::runtime_error(msg);
        }
        Hold(0.3, "HOLD GRASP", true, false);
        MoveLift(kLiftHeight, "LIFT");
        Hold(0.5, "HOLD UP", true, false);
        const double mid_rise = MidHeight() - initial_mid_z;
        const double peak_z = PeakHeight();
        left = LeftForce();
        right = RightForce();
        std::printf("[cycle %d] 提起: mid_rise=%.1fmm  peak_z=%.1fmm  L=%.3fN R=%.3fN\n",
                    number, mid_rise * 1000.0, peak_z * 1000.0, left, right);
        std::fflush(stdout);
        if (mid_rise < 0.04 || peak_z < kStandPegZ + 0.04 || std::min(left, right) < 0.05)
            throw std::runtime_error("尼龙绳未稳定提起或已滑落");
        MoveLift(0.0, "LOWER");
        Hold(0.3, "HOLD DOWN", true);
        while (g_grip > 0.0) {
            g_grip = std::max(0.0, g_grip - 150.0 * g_model->opt.timestep);
            g_data->ctrl[g_grip_act] = g_grip;
            Step("RELEASE");
        }
        Hold(0.5, "RELEASED");
        if (std::max(LeftForce(), RightForce()) > 0.02)
            throw std::runtime_error("松开后仍有触觉接触力");
        if (MeanHeight() > initial_z + 0.02)
            throw std::runtime_error("松开后尼龙绳未落回支架");
        std::printf("[cycle %d] PASS: 尼龙绳抓取、提起、悬垂、放回、释放；无数值警告\n", number);
        std::fflush(stdout);
    }

    void InitViewer()
    {
        if (!glfwInit()) throw std::runtime_error("GLFW 初始化失败");
        tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
        g_window = glfwCreateWindow(1200, 900, "universa grasp rope", nullptr, nullptr);
        if (!g_window) throw std::runtime_error("创建 GLFW 窗口失败");
        mjv_defaultCamera(&g_cam);
        mjv_defaultOption(&g_opt);
        mjv_defaultScene(&g_scn);
        mjv_makeScene(g_model, &g_scn, 4000);
        g_renderer.Init(g_model, g_window, g_render_cfg);
        g_cam.lookat[0] = 0.0;
        g_cam.lookat[1] = 0.0;
        g_cam.lookat[2] = 0.18;
        g_cam.distance = 0.58;
        g_cam.azimuth = 135;
        g_cam.elevation = -20;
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
                std::printf("Usage: universa_grasp_rope [--headless] [--cycles N] [--ros2] "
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
        std::string model_path = std::string(TIP_REPO_ROOT) + "/samples/tip/scene/universa_grasp_rope.xml";
        char error[1000] = "";
        g_model = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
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
        std::fprintf(stderr, "rope demo: %s\n", error.what());
        result = EXIT_FAILURE;
    }
    if (publisher) publisher->Stop();
    Cleanup();
    return result;
}

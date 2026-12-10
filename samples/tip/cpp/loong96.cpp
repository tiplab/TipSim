// C++ port of samples/tip/python/loong96.py: 小方块自由落体砸在
// "tip.tactile.loong" 触觉阵列插件的独立测试底座(loong_96.stl + 一块薄硅胶软体
// box + 12x8=96 点触点坐标表, 见 scene/loong96.xml)上

#include "tactile_ros2.h"

#include <cstdio>
#include <cstdlib>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <string>
#include "filament_viewer.h"

namespace
{
    // ---- GLFW/MuJoCo 可视化状态: 回调是纯 C 函数指针, 只能用全局变量存交互状态(跟
    // universa_pick_and_place.cpp/universa_finger.cpp/rh56e2_hold_cylinder.cc 完全一样的搭法). ----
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
#if mjVERSION_HEADER >= 3011000
        mjv_moveCamera(g_model, action, dx / height, dy / height, &g_cam);
#else
        mjv_moveCamera(g_model, action, dx / height, dy / height, &g_scn, &g_cam);
#endif
    }

    void Scroll(GLFWwindow * /*window*/, double /*xoffset*/, double yoffset)
    {
#if mjVERSION_HEADER >= 3011000
        mjv_moveCamera(g_model, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &g_cam);
#else
        mjv_moveCamera(g_model, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &g_scn, &g_cam);
#endif
    }

    void Render()
    {
        mjv_updateScene(g_model, g_data, &g_opt, nullptr, &g_cam, mjCAT_ALL, &g_scn);
        g_renderer.Render(g_window, g_scn);
    }

    // ---- 场景常量(跟 loong96.py 保持一致) ----
    constexpr int kRows = 12, kCols = 8;
    constexpr int kNumTaxels = kRows * kCols;
    constexpr int kDrawEvery = 15;

    // 独立测试底座, 默认当食指指尖用(跟目标系统命名一致的 tactile_42 通道), 跟 Python 版一致。
    const char *kRos2Topic = "/observation/right_hand/tactile_42";

} // namespace

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (g_render_cfg.TryParseArg(i, argc, argv)) {}
        else if (arg == "--help" || arg == "-h") {
            std::printf("Usage: %s [--renderer filament|classic] [--backend vulkan|opengl]\n", argv[0]);
            return EXIT_SUCCESS;
        }
        else {
            std::fprintf(stderr, "未知参数: %s\n", argv[i]);
            return EXIT_FAILURE;
        }
    }
    g_render_cfg.Validate();

    // 加载插件: 必须在加载模型之前做, 否则模型里的 <extension><plugin
    // plugin="tip.tactile.loong"/> 会解析失败。
    const char *so_env  = std::getenv("TIP_LOONG_PLUGIN");
    std::string so_path = so_env ? so_env : std::string(TIP_LIB_DIR) + "/libtip_tactile_loong.so";
    mj_loadPluginLibrary(so_path.c_str());

    std::string model_path  = std::string(TIP_REPO_ROOT) + "/samples/tip/scene/loong96.xml";
    char        error[1000] = "";
    g_model                 = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
    if (!g_model) mju_error("模型加载失败: %s", error);
    g_data = mj_makeData(g_model);

    int sensor_id = mj_name2id(g_model, mjOBJ_SENSOR, "loong96_tactile");
    if (sensor_id < 0) mju_error("模型缺少 loong96_tactile 传感器");
    int sensor_adr = g_model->sensor_adr[sensor_id];
    if (g_model->sensor_dim[sensor_id] != kNumTaxels) {
        mju_error("loong96_tactile 维度对不上(期望 %d, 实际 %d)", kNumTaxels,
                  g_model->sensor_dim[sensor_id]);
    }

    tip::TactileRos2Publisher ros2_pub(g_model, g_data,
                                          {
                                              { kRos2Topic, "loong96_tactile", kRows, kCols },
                                          });

    // 打开 GLFW 3D 窗口(跟 rh56e2_hold_cylinder.cc/universa_pick_and_place.cpp/universa_finger.cpp
    // 一样的最小可视化搭法)。
    if (!glfwInit()) mju_error("GLFW 初始化失败");
    tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
    g_window = glfwCreateWindow(1000, 800, "loong96", nullptr, nullptr);

    mjv_defaultCamera(&g_cam);
    mjv_defaultOption(&g_opt);
    mjv_defaultScene(&g_scn);
    mjv_makeScene(g_model, &g_scn, 2000);
    g_renderer.Init(g_model, g_window, g_render_cfg);

    glfwSetMouseButtonCallback(g_window, MouseButton);
    glfwSetCursorPosCallback(g_window, MouseMove);
    glfwSetScrollCallback(g_window, Scroll);

    std::printf("小方块自由落体砸向 loong96 触觉阵列(关掉 3D 窗口结束)……\n\n");
    std::fflush(stdout);

    int k = 0;
    while (!glfwWindowShouldClose(g_window)) {
        mj_step(g_model, g_data);
        ++k;
        if (k % kDrawEvery == 0) {
            Render();
            const mjtNum *sd     = g_data->sensordata + sensor_adr;
            double        total  = mju_sum(sd, kNumTaxels);
            double        peak   = 0.0;
            int           active = 0;
            for (int i = 0; i < kNumTaxels; ++i) {
                if (sd[i] > peak) peak = sd[i];
                if (sd[i] > 1e-6) ++active;
            }
            std::printf("t=%6.2fs  total=%6.2fN  peak=%5.3fN  active=%3d\n", g_data->time, total, peak,
                        active);
            std::fflush(stdout);
        }
    }

    ros2_pub.Stop();
    g_renderer.Cleanup();
    mjv_freeScene(&g_scn);
    glfwDestroyWindow(g_window);
    glfwTerminate();
    mj_deleteData(g_data);
    mj_deleteModel(g_model);
    return EXIT_SUCCESS;
}

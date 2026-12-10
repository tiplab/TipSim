#include "tactile_ros2.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <string>
#include <vector>
#include "filament_viewer.h"

namespace
{
    // ---- 1) MuJoCo 可视化状态：GLFW 回调是纯 C 函数指针，只能用全局变量存交互状态
    // （跟 MuJoCo 官方 sample/basic.cc 的写法一致）。----
    mjModel   *g_model = nullptr;
    mjData    *g_data  = nullptr;
    mjvCamera  g_cam;
    mjvOption  g_opt;
    mjvScene   g_scn;
    tip::RenderConfig   g_render_cfg;
    tip::SampleRenderer g_renderer;

    bool   g_button_left = false, g_button_middle = false, g_button_right = false;
    double g_lastx = 0, g_lasty = 0;

    // ---- 2) 鼠标/键盘回调：拖拽转视角、滚轮缩放。----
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

    // ---- 3) 手指屈曲执行器名字（position servo，屈曲方向为关节负角）。----
    const char *kGraspActuators[] = {
        "sz_zj_actuator",  "sz_zf_actuator",  "zz_zj_actuator",  "zz_zf_actuator",  "wmz_zj_actuator",
        "wmz_zf_actuator", "xmz_zj_actuator", "xmz_zf_actuator", "dmz_jd_actuator",
    };
    constexpr int kNumActuators = sizeof(kGraspActuators) / sizeof(kGraspActuators[0]);

    constexpr double kTarget        = -1.5; // 手指屈曲目标角 (rad)
    constexpr double kCyclePeriod   = 6.0;  // 一次"抓紧再松开"循环的仿真秒数
    constexpr double kRefreshPeriod = 0.2;  // 每隔多少仿真秒刷新一次终端读数表

    // 表面 key、友好名、(rows, cols)——顺序即终端表格的打印顺序。跟
    // tools/build_loong_model.py::SURFACES 里同一表面的 rows/cols 保持一致。
    struct SurfaceSpec
    {
        const char *key;
        const char *label;
        int         rows, cols;
        const char *topic_id; // ROS2 topic 后缀; nullptr 表示没有映射, 用 key 派生(见下)
    };
    // topic_id 跟 samples/inspire/python/rh56e2_hold_cylinder.py::TACTILE_TOPIC_ID 保持一致:
    // 11 个表面有对应 id, dmz_zz 用 key 派生后缀, 5 个 zd 指端拼接到各自 zj 话题。
    const SurfaceSpec kSurfaces[] = {
        { "zhangxin_touch_face", "Palm", 8, 14, "61" },
        { "sz_zj_touch_face", "Index tip", 12, 8, "42" },
        { "sz_zf_touch_face", "Index pad", 10, 8, "43" },
        { "sz_zd_touch_face", "Index end", 3, 3, nullptr },
        { "zz_zj_touch_face", "Middle tip", 12, 8, "32" },
        { "zz_zf_touch_face", "Middle pad", 10, 8, "33" },
        { "zz_zd_touch_face", "Middle end", 3, 3, nullptr },
        { "wmz_zj_touch_face", "Ring tip", 12, 8, "22" },
        { "wmz_zf_touch_face", "Ring pad", 10, 8, "23" },
        { "wmz_zd_touch_face", "Ring end", 3, 3, nullptr },
        { "xmz_zj_touch_face", "Pinky tip", 12, 8, "12" },
        { "xmz_zf_touch_face", "Pinky pad", 10, 8, "13" },
        { "xmz_zd_touch_face", "Pinky end", 3, 3, nullptr },
        { "dmz_zj_touch_face", "Thumb tip", 12, 8, "52" },
        { "dmz_zf_touch_face", "Thumb pad", 12, 8, "54" },
        { "dmz_zz_touch_face", "Thumb mid", 3, 3, nullptr },
        { "dmz_zd_touch_face", "Thumb end", 3, 3, nullptr },
    };
    constexpr int kNumSurfaces = sizeof(kSurfaces) / sizeof(kSurfaces[0]);

    // 把 kSurfaces 转成 TactileRos2Publisher 要的 topic 列表: topic 后缀有映射的用 topic_id,
    // 没有的用 key 去掉 "_touch_face" 后缀。zd/zj 拼接成 15x8, 保持传感器原有行列顺序。
    std::vector<tip::TactileTopic> BuildRos2Topics()
    {
        constexpr char                    kFaceSuffix[]  = "_touch_face";
        constexpr int                     kFaceSuffixLen = sizeof(kFaceSuffix) - 1;
        std::vector<tip::TactileTopic> out;
        out.reserve(kNumSurfaces);
        for (int i = 0; i < kNumSurfaces; ++i) {
            const SurfaceSpec& s   = kSurfaces[i];
            std::string        key = s.key;
            if (key.ends_with("_zd_touch_face")) continue;
            std::string suffix     = s.topic_id ? s.topic_id : key.substr(0, key.size() - kFaceSuffixLen);

            tip::TactileTopic t;
            t.topic       = "/observation/right_hand/tactile_" + suffix;
            t.sensor_name = key + "_tactile";
            t.rows        = s.rows;
            t.cols        = s.cols;
            if (key.ends_with("_zj_touch_face")) {
                t.prepend_sensor_name = key.substr(0, key.find("_zj_touch_face")) +
                                        "_zd_touch_face_tactile";
                t.prepend_rows = 3;
                t.prepend_cols = 3;
            }
            out.push_back(std::move(t));
        }
        return out;
    }

    // ---- 4) 在终端里原地刷新 17 个表面的读数表：先把光标移回表格起始行再重新打印一遍，
    // 看起来是"同一张表在刷新"而不是不断往下滚屏。----
    int g_lines_printed = 0;

    void PrintSurfaceTable(const mjModel *m, const mjtNum *sensordata, const int *adr, const char *phase)
    {
        if (g_lines_printed > 0) {
            std::printf("\x1b[%dA", g_lines_printed);
        }
        std::printf("===== %s (t=%.2fs) =====\x1b[K\n", phase, g_data->time);
        double grand = 0.0;
        for (int i = 0; i < kNumSurfaces; ++i) {
            const SurfaceSpec& s   = kSurfaces[i];
            int                dim = s.rows * s.cols;
            double             sum = 0, peak = 0;
            int                active = 0;
            for (int t = 0; t < dim; ++t) {
                double v  = sensordata[adr[i] + t];
                sum      += v;
                if (v > peak) peak = v;
                if (v > 1e-6) ++active;
            }
            grand += sum;
            std::printf("  %-12s [%2dx%-2d]  Sigma=%7.3fN  peak=%6.3fN  active=%3d\x1b[K\n", s.label,
                        s.rows, s.cols, sum, peak, active);
        }
        std::printf("  ----- whole-hand Sigma = %.3f N -----\x1b[K\n", grand);
        g_lines_printed = kNumSurfaces + 2;
        std::fflush(stdout); // stdout 重定向到管道/文件时是全缓冲，不手动 flush 不会实时显示
    }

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

    // ---- 5) 加载插件：必须在加载模型之前做，否则模型里的
    // <extension><plugin plugin="tip.tactile.loong"/> 会解析失败。----
    const char *so_env  = std::getenv("TIP_LOONG_PLUGIN");
    std::string so_path = so_env ? so_env : std::string(TIP_LIB_DIR) + "/libtip_tactile_loong.so";
    mj_loadPluginLibrary(so_path.c_str());

    // ---- 6) 加载模型：samples/inspire/scene/rh56e2_hold_cylinder.xml，构建完之后就是普通的 mjModel/mjData。----
    std::string model_path  = std::string(TIP_REPO_ROOT) + "/samples/inspire/scene/rh56e2_hold_cylinder.xml";
    char        error[1000] = "";
    g_model                 = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
    if (!g_model) {
        mju_error("模型加载失败: %s", error);
    }
    g_data = mj_makeData(g_model);

    // 大拇指初始角度设为张开状态：dmz_jd_joint 的活动范围两端里，range[0]（关节下限）
    // 对应大拇指往外张开、远离掌心/食指的那一端（range[1]=0 则是相对收拢的一端）。
    int dmz_jd_jid = mj_name2id(g_model, mjOBJ_JOINT, "dmz_jd_joint");
    if (dmz_jd_jid >= 0) {
        g_data->qpos[g_model->jnt_qposadr[dmz_jd_jid]] = g_model->jnt_range[2 * dmz_jd_jid];
    }

    mj_forward(g_model, g_data);

    // ---- 7) 索引传感器 + 执行器：每个表面在 sensordata 里的起始偏移只需要查一次；
    // act_ids 是每根手指屈曲执行器的下标，驱动抓取用。----
    int sensor_adr[kNumSurfaces];
    for (int i = 0; i < kNumSurfaces; ++i) {
        int sid = mj_name2id(g_model, mjOBJ_SENSOR, (std::string(kSurfaces[i].key) + "_tactile").c_str());
        if (sid < 0) {
            mju_error("模型里找不到 %s_tactile 传感器", kSurfaces[i].key);
        }
        if (g_model->sensor_dim[sid] != kSurfaces[i].rows * kSurfaces[i].cols) {
            mju_error("%s_tactile 维度对不上，模型可能需要用 tools/build_loong_model.py 重新生成",
                      kSurfaces[i].key);
        }
        sensor_adr[i] = g_model->sensor_adr[sid];
    }
    int act_ids[kNumActuators];
    for (int i = 0; i < kNumActuators; ++i) {
        act_ids[i] = mj_name2id(g_model, mjOBJ_ACTUATOR, kGraspActuators[i]);
        if (act_ids[i] < 0) {
            std::fprintf(stderr, "[警告] 找不到执行器 %s\n", kGraspActuators[i]);
        }
    }

    tip::TactileRos2Publisher ros2_pub(g_model, g_data, BuildRos2Topics());

    // ---- 8) 打开 GLFW 3D 窗口：跟 MuJoCo 官方 sample/basic.cc 一样的最小可视化搭法。----
    if (!glfwInit()) {
        mju_error("GLFW 初始化失败");
    }
    tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
    GLFWwindow *window = glfwCreateWindow(1200, 900, "loong grasp demo", nullptr, nullptr);

    mjv_defaultCamera(&g_cam);
    mjv_defaultOption(&g_opt);
    mjv_defaultScene(&g_scn);
    mjv_makeScene(g_model, &g_scn, 2000);
    g_renderer.Init(g_model, window, g_render_cfg);

    glfwSetMouseButtonCallback(window, MouseButton);
    glfwSetCursorPosCallback(window, MouseMove);
    glfwSetScrollCallback(window, Scroll);

    // ---- 9) 主循环：手指屈曲角随仿真时间做一个三角波（前半周期从 0 抓到 kTarget，后半
    // 周期松开回 0），抓一次松一次不停循环，直到用户关掉窗口；每帧推进仿真、渲染画面，
    // 每隔 kRefreshPeriod 仿真秒刷新一次终端读数表。----
    std::printf("循环抓取/松开圆柱体……(关掉 3D 窗口结束)\n\n");
    std::fflush(stdout);
    double next_refresh = 0.0;
    while (!glfwWindowShouldClose(window)) {
        mjtNum simstart = g_data->time;
        while (g_data->time - simstart < 1.0 / 60.0) {
            double phase = std::fmod(g_data->time, kCyclePeriod) / kCyclePeriod; // 0..1 一个循环
            double frac  = phase < 0.5 ? phase * 2.0 : (1.0 - phase) * 2.0;      // 0->1->0 三角波
            for (int i = 0; i < kNumActuators; ++i) {
                if (act_ids[i] < 0) continue;
                g_data->ctrl[act_ids[i]] = kTarget * frac;
            }
            mj_step(g_model, g_data);
        }
        if (g_data->time >= next_refresh) {
            double      phase = std::fmod(g_data->time, kCyclePeriod) / kCyclePeriod;
            const char *label = phase < 0.5 ? "grasping" : "releasing";
            PrintSurfaceTable(g_model, g_data->sensordata, sensor_adr, label);
            next_refresh = g_data->time + kRefreshPeriod;
        }

        mjv_updateScene(g_model, g_data, &g_opt, nullptr, &g_cam, mjCAT_ALL, &g_scn);
        g_renderer.Render(window, g_scn);
    }

    // ---- 10) 收尾：释放可视化资源和模型。----
    ros2_pub.Stop();
    g_renderer.Cleanup();
    mjv_freeScene(&g_scn);
    glfwDestroyWindow(window);
    glfwTerminate();
    mj_deleteData(g_data);
    mj_deleteModel(g_model);
    return EXIT_SUCCESS;
}

#include "tactile_ros2.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <string>
#include "filament_viewer.h"

namespace
{
    // ---- GLFW/MuJoCo 可视化状态: 回调是纯 C 函数指针, 只能用全局变量存交互状态(跟
    // rh56e2_hold_cylinder.cpp/universa_grasp_jelly.cpp 完全一样的搭法). ----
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

    // 食指/拇指各三块触觉表面(pad/tip/tip-end), 顺序即下面 kIndexSurfaces/kThumbSurfaces。
    struct SurfaceSpec
    {
        const char *key;
        int         rows, cols;
    };
    const SurfaceSpec kIndexSurfaces[] = {
        { "sz_zf_touch_face", 10, 8 },
        { "sz_zj_touch_face", 12, 8 },
        { "sz_zd_touch_face", 3, 3 },
    };
    const SurfaceSpec kThumbSurfaces[] = {
        { "dmz_zf_touch_face", 12, 8 },
        { "dmz_zj_touch_face", 12, 8 },
        { "dmz_zd_touch_face", 3, 3 },
    };
    constexpr int kNumIndexSurf = sizeof(kIndexSurfaces) / sizeof(kIndexSurfaces[0]);
    constexpr int kNumThumbSurf = sizeof(kThumbSurfaces) / sizeof(kThumbSurfaces[0]);

    constexpr int    kSettleSteps    = 1000;     // 果冻先在支架上稳定这么多步, 手指(含拇指)保持张开
    constexpr double kDmzJd          = 0.0;      // 拇指根部合拢角(rad, dmz_jd_joint); 张开状态是关节
                                                 // 范围的另一端(见 main() 里用 jnt_range 读取)
    constexpr double kSzMax          = 1.35;     // 食指屈曲上限(rad)兜底, 达不到力阈值也不会无限屈曲
    constexpr double kSzStep         = 0.0003;   // 食指每步屈曲的增量(rad)
    constexpr double kForceThreshold = 1.0;      // N, 食指/拇指各自三块表面合力到这个值就认为捏稳
    constexpr double kLiftHeight     = 0.05;     // 捏稳之后提起的高度(m)
    constexpr double kLiftStep       = 0.000015; // 每步提升/放下的增量(m)
    constexpr int    kHoldSteps      = 300;      // 捏紧到位/提起到位/放下到位/松开到位后各保持多少步
    constexpr int    kDrawEvery      = 15;       // 每多少个物理步刷新一次窗口/打印

    struct Indices
    {
        int sz_zf_act = -1, sz_zj_act = -1, dmz_jd_act = -1, lift_act = -1;
        int index_adr[kNumIndexSurf], index_dim[kNumIndexSurf];
        int thumb_adr[kNumThumbSurf], thumb_dim[kNumThumbSurf];
    } g_idx;

    void ResolveIndices(const mjModel *m)
    {
        g_idx.sz_zf_act  = mj_name2id(m, mjOBJ_ACTUATOR, "sz_zf_actuator");
        g_idx.sz_zj_act  = mj_name2id(m, mjOBJ_ACTUATOR, "sz_zj_actuator");
        g_idx.dmz_jd_act = mj_name2id(m, mjOBJ_ACTUATOR, "dmz_jd_actuator");
        g_idx.lift_act   = mj_name2id(m, mjOBJ_ACTUATOR, "lift_actuator");
        if (g_idx.sz_zf_act < 0 || g_idx.sz_zj_act < 0 || g_idx.dmz_jd_act < 0 || g_idx.lift_act < 0) {
            mju_error("模型缺少 sz_zf_actuator/sz_zj_actuator/dmz_jd_actuator/lift_actuator");
        }
        for (int i = 0; i < kNumIndexSurf; ++i) {
            const SurfaceSpec& s   = kIndexSurfaces[i];
            int                sid = mj_name2id(m, mjOBJ_SENSOR, (std::string(s.key) + "_tactile").c_str());
            if (sid < 0) mju_error("模型缺少 %s_tactile 传感器", s.key);
            g_idx.index_adr[i] = m->sensor_adr[sid];
            g_idx.index_dim[i] = s.rows * s.cols;
        }
        for (int i = 0; i < kNumThumbSurf; ++i) {
            const SurfaceSpec& s   = kThumbSurfaces[i];
            int                sid = mj_name2id(m, mjOBJ_SENSOR, (std::string(s.key) + "_tactile").c_str());
            if (sid < 0) mju_error("模型缺少 %s_tactile 传感器", s.key);
            g_idx.thumb_adr[i] = m->sensor_adr[sid];
            g_idx.thumb_dim[i] = s.rows * s.cols;
        }
    }

    double IndexTotal(const mjData *d)
    {
        double sum = 0.0;
        for (int i = 0; i < kNumIndexSurf; ++i)
            sum += mju_sum(d->sensordata + g_idx.index_adr[i], g_idx.index_dim[i]);
        return sum;
    }

    double ThumbTotal(const mjData *d)
    {
        double sum = 0.0;
        for (int i = 0; i < kNumThumbSurf; ++i)
            sum += mju_sum(d->sensordata + g_idx.thumb_adr[i], g_idx.thumb_dim[i]);
        return sum;
    }

    // 推进一步仿真; 每 kDrawEvery 步刷新一次窗口 + 打印一行触觉读数(等价于 .py advance() 里
    // draw_every=15 的节流, 只是把 matplotlib 热力图换成终端打印)。返回窗口是否还开着。
    bool Step(const char *phase)
    {
        mj_step(g_model, g_data);

        static int k = 0;
        if (++k % kDrawEvery == 0) {
            Render();
            std::printf("\r%-24s index=%6.2fN  thumb=%6.2fN   \x1b[K", phase, IndexTotal(g_data),
                        ThumbTotal(g_data));
            std::fflush(stdout);
        }
        return !glfwWindowShouldClose(g_window);
    }

    void Graspjelly(double dmz_jd_open)
    {
        std::printf("果冻在支架上稳定……\n");
        g_data->ctrl[g_idx.sz_zf_act] = 0.0;
        g_data->ctrl[g_idx.sz_zj_act] = 0.0;
        g_data->ctrl[g_idx.lift_act]  = 0.0;
        for (int i = 0; i < kSettleSteps; ++i) {
            if (!Step("settling jelly on stand")) return;
        }

        std::printf("循环捏紧/提起/放下/松开果冻……(关掉 3D 窗口结束)\n");
        int    cycle       = 0;
        double sz_a        = 0.0;
        double dmz_jd_a    = dmz_jd_open;
        // 拇指从张开到 kDmzJd 对位角这段行程, 换算成一个每步的增量, 让它单独推进时跟食指的
        // kSzStep/kSzMax 走差不多的步数(纯粹为了两者节奏接近, 不是强制同步)。
        double dmz_jd_step = std::abs(kDmzJd - dmz_jd_open) / (kSzMax / kSzStep);
        double lift        = 0.0;

        while (!glfwWindowShouldClose(g_window)) {
            ++cycle;
            char phase[64];

            // 1) 捏紧: 食指和拇指各自独立推进——哪一侧先摸到自己的力阈值(或先走到自己的行程
            // 上限)就自己先停住不再动, 另一侧继续动, 直到两侧都停了才算这一轮捏紧结束。
            bool sz_done = false, dmz_done = false;
            while (!(sz_done && dmz_done)) {
                if (!sz_done) {
                    sz_a                          = std::min(sz_a + kSzStep, kSzMax);
                    g_data->ctrl[g_idx.sz_zf_act] = -sz_a;
                    g_data->ctrl[g_idx.sz_zj_act] = -sz_a;
                }
                if (!dmz_done) {
                    dmz_jd_a = dmz_jd_a < kDmzJd ? std::min(dmz_jd_a + dmz_jd_step, kDmzJd)
                                                 : std::max(dmz_jd_a - dmz_jd_step, kDmzJd);
                    g_data->ctrl[g_idx.dmz_jd_act] = dmz_jd_a;
                }
                std::snprintf(phase, sizeof(phase), "SQUEEZE (cycle %d)", cycle);
                if (!Step(phase)) return;
                double index_now = IndexTotal(g_data);
                double thumb_now = ThumbTotal(g_data);
                if (!sz_done && (index_now >= kForceThreshold || sz_a >= kSzMax)) sz_done = true;
                if (!dmz_done && (thumb_now >= kForceThreshold || dmz_jd_a == kDmzJd)) dmz_done = true;
            }
            const char *sz_reason  = sz_a < kSzMax ? "达到力阈值" : "到达 SZ_MAX 兜底";
            const char *dmz_reason = dmz_jd_a != kDmzJd ? "达到力阈值" : "到达 DMZ_JD 兜底";
            std::printf(
                "\n[cycle %d] 食指屈曲到 %.2frad(%s) index=%.2fN  拇指合拢到 %.2frad(%s) thumb=%.2fN\n",
                cycle, sz_a, sz_reason, IndexTotal(g_data), dmz_jd_a, dmz_reason, ThumbTotal(g_data));
            std::snprintf(phase, sizeof(phase), "HOLD (cycle %d)", cycle);
            for (int i = 0; i < kHoldSteps; ++i) {
                if (!Step(phase)) return;
            }

            // 2) 捏稳之后整体提起
            while (lift < kLiftHeight) {
                lift                         = std::min(lift + kLiftStep, kLiftHeight);
                g_data->ctrl[g_idx.lift_act] = lift;
                std::snprintf(phase, sizeof(phase), "LIFT (cycle %d)", cycle);
                if (!Step(phase)) return;
            }
            std::snprintf(phase, sizeof(phase), "HOLD UP (cycle %d)", cycle);
            for (int i = 0; i < kHoldSteps; ++i) {
                if (!Step(phase)) return;
            }

            // 3) 放回支架
            while (lift > 0.0) {
                lift                         = std::max(lift - kLiftStep, 0.0);
                g_data->ctrl[g_idx.lift_act] = lift;
                std::snprintf(phase, sizeof(phase), "LOWER (cycle %d)", cycle);
                if (!Step(phase)) return;
            }
            std::snprintf(phase, sizeof(phase), "HOLD DOWN (cycle %d)", cycle);
            for (int i = 0; i < kHoldSteps; ++i) {
                if (!Step(phase)) return;
            }

            // 4) 松开: 食指和拇指各自独立往回松(捏紧阶段两者可能不是同时停的, 松开也不能再假设
            // 两者进度成比例), 回到下一轮开始前"大拇指张开"的姿态
            while (sz_a > 0.0 || dmz_jd_a != dmz_jd_open) {
                sz_a     = std::max(sz_a - kSzStep, 0.0);
                dmz_jd_a = dmz_jd_a < dmz_jd_open ? std::min(dmz_jd_a + dmz_jd_step, dmz_jd_open)
                                                  : std::max(dmz_jd_a - dmz_jd_step, dmz_jd_open);
                g_data->ctrl[g_idx.sz_zf_act]  = -sz_a;
                g_data->ctrl[g_idx.sz_zj_act]  = -sz_a;
                g_data->ctrl[g_idx.dmz_jd_act] = dmz_jd_a;
                std::snprintf(phase, sizeof(phase), "RELEASE (cycle %d)", cycle);
                if (!Step(phase)) return;
            }
            std::snprintf(phase, sizeof(phase), "OPEN (cycle %d)", cycle);
            for (int i = 0; i < kHoldSteps; ++i) {
                if (!Step(phase)) return;
            }
        }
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

    // 加载插件: 必须在加载模型之前做, 否则模型里的 <extension><plugin
    // plugin="tip.tactile.loong"/> 会解析失败。
    const char *so_env  = std::getenv("TIP_LOONG_PLUGIN");
    std::string so_path = so_env ? so_env : std::string(TIP_LIB_DIR) + "/libtip_tactile_loong.so";
    mj_loadPluginLibrary(so_path.c_str());

    std::string model_path =
        std::string(TIP_REPO_ROOT) + "/samples/inspire/scene/rh56e2_grasp_jelly.xml";
    char error[1000] = "";
    g_model          = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
    if (!g_model) mju_error("模型加载失败: %s", error);
    g_data = mj_makeData(g_model);
    ResolveIndices(g_model);

    // 将 zd 居中补零至 8 列并拼接在 zj 上方, 保持传感器原有行列顺序,
    // 以原 zj 话题发布 15x8 图像。
    tip::TactileRos2Publisher ros2_pub(
        g_model, g_data,
        {
            { "/observation/right_hand/tactile_43", "sz_zf_touch_face_tactile", 10, 8 },
            { "/observation/right_hand/tactile_42", "sz_zj_touch_face_tactile", 12, 8,
              "sz_zd_touch_face_tactile", 3, 3 },
            { "/observation/right_hand/tactile_54", "dmz_zf_touch_face_tactile", 12, 8 },
            { "/observation/right_hand/tactile_52", "dmz_zj_touch_face_tactile", 12, 8,
              "dmz_zd_touch_face_tactile", 3, 3 },
        });

    // 拇指先是张开状态: dmz_jd_joint 关节范围两端里, range[0] 是张开、远离掌心/食指的那一端
    // (跟 rh56e2_hold_cylinder.cpp 里对同一个关节的用法一致), 稳定阶段拇指是张开的, 直到 SQUEEZE
    // 阶段才主动合拢到 kDmzJd 对位角。
    int dmz_jd_jid = mj_name2id(g_model, mjOBJ_JOINT, "dmz_jd_joint");
    if (dmz_jd_jid < 0) mju_error("模型缺少 dmz_jd_joint 关节");
    double dmz_jd_open                             = g_model->jnt_range[2 * dmz_jd_jid];
    g_data->qpos[g_model->jnt_qposadr[dmz_jd_jid]] = dmz_jd_open;
    g_data->ctrl[g_idx.dmz_jd_act]                 = dmz_jd_open;
    mj_forward(g_model, g_data);

    // 打开 GLFW 3D 窗口(跟 rh56e2_hold_cylinder.cpp/universa_grasp_jelly.cpp 一样的最小可视化搭法)。
    if (!glfwInit()) mju_error("GLFW 初始化失败");
    tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
    g_window = glfwCreateWindow(1200, 900, "inspire grasp jelly", nullptr, nullptr);

    mjv_defaultCamera(&g_cam);
    mjv_defaultOption(&g_opt);
    mjv_defaultScene(&g_scn);
    mjv_makeScene(g_model, &g_scn, 2000);
    g_renderer.Init(g_model, g_window, g_render_cfg);

    glfwSetMouseButtonCallback(g_window, MouseButton);
    glfwSetCursorPosCallback(g_window, MouseMove);
    glfwSetScrollCallback(g_window, Scroll);

    Graspjelly(dmz_jd_open);

    ros2_pub.Stop();
    g_renderer.Cleanup();
    mjv_freeScene(&g_scn);
    glfwDestroyWindow(g_window);
    glfwTerminate();
    mj_deleteData(g_data);
    mj_deleteModel(g_model);
    return EXIT_SUCCESS;
}

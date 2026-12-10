// C++ port of samples/tip/python/universa_finger.py: 支持刚体压头（sphere/cuboid/cube/nut）
// 与柔性体（soft_bunny/soft_sphere/soft_cube/soft_ellipsoid）按压单个 UniSense 触觉手指，
// 柔性体在法向稳态后以恒定角速度做锥面变角度按压并在 3D 窗口中用红色箭头实时绘制施力方向。

#include "tactile_ros2.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <tinyxml2.h>
#include "filament_viewer.h"

namespace
{
    // ---- GLFW/MuJoCo 可视化状态: 回调是纯 C 函数指针, 只能用全局变量存交互状态(跟
    // universa_pick_and_place.cpp/rh56e2_hold_cylinder.cc 完全一样的搭法). ----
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

    // ---- 场景常量(跟 universa_finger.py 保持一致) ----
    constexpr int kRows = 10, kCols = 8;
    constexpr int kNumTaxels = kRows * kCols;
    constexpr int kDrawEvery = 15;
    constexpr double kPi = 3.14159265358979323846;

    // 刚体压力斜坡: 0 -> kFMax(N) 线性增加, kRampTime 秒后到达, 之后维持在 kFMax。
    constexpr double kFMax     = 35.0;
    constexpr double kRampTime = 8.0;

    // 柔性体法向稳态 + 恒速变角按压参数
    constexpr double kSoftFMax          = 4.0;   // N
    constexpr double kSoftRampTime      = 1.2;   // s
    constexpr double kSoftStabilizeTime = 0.6;   // s
    constexpr double kSoftTiltMaxDeg    = 22.0;  // deg
    constexpr double kSoftTiltRampTime  = 0.5;   // s
    constexpr double kSoftSweepOmegaDps = 90.0;  // deg/s
    constexpr double kSoftSweepTime     = 4.0;   // s

    double AppliedForce(double t) { return std::min(kFMax, kFMax * t / kRampTime); }

    bool IsSoftObject(const std::string& object)
    {
        return object == "soft_bunny" || object == "soft_sphere" ||
               object == "soft_cube" || object == "soft_ellipsoid";
    }

    bool IsValidObject(const std::string& object)
    {
        return object == "sphere" || object == "cuboid" || object == "cube" || object == "nut" ||
               IsSoftObject(object);
    }

    // 单指力校验模型, 没有真实手上的具体位置对应关系, 发到跟目标系统同一套命名下的
    // tactile_54(拇指指尖通道), 跟 Python 版一致。
    const char *kRos2Topic = "/observation/right_hand/tactile_54";

    struct CliOptions {
        std::string object = "sphere";
        bool headless = false;
        int cycles = 0;
        bool no_ros2 = false;
        bool help = false;
    };

    void PrintUsage(const char *program)
    {
        std::printf("用法: %s [--object {sphere,cuboid,cube,nut,soft_bunny,soft_sphere,soft_cube,soft_ellipsoid}] "
                    "[--headless] [--cycles N] [--no-ros2] "
                    "[--renderer filament|classic] [--backend vulkan|opengl]\n"
                    "  刚体压头: sphere(默认), cuboid, cube, nut\n"
                    "  柔性体:   soft_bunny, soft_sphere, soft_cube, soft_ellipsoid\n"
                    "  --headless  无窗口运行并验证触觉输出\n"
                    "  --cycles N  柔性体变角度按压轮数(headless 默认 1)\n"
                    "  --no-ros2   不发布 ROS2 触觉数据\n"
                    "  -h, --help  显示帮助\n", program);
    }

    CliOptions ParseArgs(int argc, char **argv)
    {
        CliOptions opts;
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            if (arg == "-h" || arg == "--help") {
                PrintUsage(argv[0]);
                opts.help = true;
                return opts;
            }
            if (g_render_cfg.TryParseArg(i, argc, argv)) continue;
            if (arg == "--object") {
                if (++i == argc) throw std::invalid_argument("--object 缺少参数");
                opts.object = argv[i];
            }
            else if (arg.starts_with("--object=")) opts.object = arg.substr(9);
            else if (arg == "--headless") opts.headless = true;
            else if (arg == "--no-ros2") opts.no_ros2 = true;
            else if (arg == "--cycles") {
                if (++i == argc) throw std::invalid_argument("--cycles 缺少参数");
                opts.cycles = std::stoi(argv[i]);
                if (opts.cycles < 0) throw std::invalid_argument("--cycles 不能为负数");
            }
            else if (arg.starts_with("--cycles=")) {
                opts.cycles = std::stoi(arg.substr(9));
                if (opts.cycles < 0) throw std::invalid_argument("--cycles 不能为负数");
            }
            else throw std::invalid_argument("未知参数: " + arg);
        }
        if (!IsValidObject(opts.object)) {
            throw std::invalid_argument(
                "未知按压对象: " + opts.object +
                "; 可选 sphere, cuboid, cube, nut, soft_bunny, soft_sphere, soft_cube, soft_ellipsoid");
        }
        if (opts.cycles == 0 && opts.headless) opts.cycles = 1;
        return opts;
    }

    tinyxml2::XMLElement *FindChildByNameAttr(tinyxml2::XMLElement *parent, const char *tag, const char *name_val)
    {
        if (!parent) return nullptr;
        for (auto *el = parent->FirstChildElement(tag); el; el = el->NextSiblingElement(tag)) {
            if (el->Attribute("name", name_val)) return el;
        }
        return nullptr;
    }

    void AddForceArrowMocap(tinyxml2::XMLDocument& xml, tinyxml2::XMLElement *worldbody)
    {
        auto *arrow = xml.NewElement("body");
        arrow->SetAttribute("name", "force_arrow");
        arrow->SetAttribute("mocap", "true");
        arrow->SetAttribute("pos", "0.035386 0.015 0.04");
        worldbody->InsertEndChild(arrow);

        auto add_geom = [&](const char *name, const char *size, const char *pos, const char *rgba) {
            auto *g = xml.NewElement("geom");
            g->SetAttribute("name", name);
            g->SetAttribute("type", "cylinder");
            g->SetAttribute("size", size);
            g->SetAttribute("pos", pos);
            g->SetAttribute("rgba", rgba);
            g->SetAttribute("mass", "0");
            g->SetAttribute("contype", "0");
            g->SetAttribute("conaffinity", "0");
            arrow->InsertEndChild(g);
        };
        add_geom("arrow_shaft", "0.0014 0.014", "0 0 -0.022", "0.95 0.22 0.18 0.95");
        add_geom("arrow_head_1", "0.0036 0.0018", "0 0 -0.0062", "1.0 0.28 0.15 1.0");
        add_geom("arrow_head_2", "0.0023 0.0018", "0 0 -0.0032", "1.0 0.28 0.15 1.0");
        add_geom("arrow_head_3", "0.0010 0.0015", "0 0 -0.0010", "1.0 0.28 0.15 1.0");
    }

    void AddSoftProbe(tinyxml2::XMLDocument& xml, tinyxml2::XMLElement *root, const std::string& object)
    {
        auto *option = root->FirstChildElement("option");
        option->SetAttribute("integrator", "discrete");
        option->SetAttribute("solver", "CG");
        option->SetAttribute("tolerance", "1e-6");
        option->SetAttribute("iterations", "80");

        if (!root->FirstChildElement("size")) {
            auto *sz = xml.NewElement("size");
            sz->SetAttribute("memory", "30M");
            root->InsertAfterChild(option, sz);
        }
        auto *stat = root->FirstChildElement("statistic");
        if (!stat) {
            stat = xml.NewElement("statistic");
            root->InsertAfterChild(option, stat);
        }
        stat->SetAttribute("center", "0.035 0.015 0.025");
        stat->SetAttribute("extent", "0.18");

        auto *custom = root->FirstChildElement("custom");
        if (auto *rigid_txt = FindChildByNameAttr(custom, "text", "universa_rigid")) {
            custom->DeleteChild(rigid_txt);
        }

        auto *worldbody = root->FirstChildElement("worldbody");
        auto *probe = FindChildByNameAttr(worldbody, "body", "probe");
        if (!probe) throw std::runtime_error("场景缺少 probe body");
        probe->SetAttribute("pos", "0.035386 0.015 0.033");
        probe->SetAttribute("gravcomp", "1");
        probe->DeleteChildren();

        auto *inertial = xml.NewElement("inertial");
        inertial->SetAttribute("pos", "0 0 0");
        inertial->SetAttribute("mass", "0.03");
        inertial->SetAttribute("diaginertia", "2e-6 2e-6 2e-6");
        probe->InsertEndChild(inertial);

        auto add_joint = [&](const char *name, const char *type, const char *axis,
                             const char *range, const char *stiffness, const char *damping) {
            auto *j = xml.NewElement("joint");
            j->SetAttribute("name", name);
            j->SetAttribute("type", type);
            j->SetAttribute("axis", axis);
            j->SetAttribute("range", range);
            if (stiffness) j->SetAttribute("stiffness", stiffness);
            j->SetAttribute("damping", damping);
            probe->InsertEndChild(j);
        };
        add_joint("probe_x", "slide", "1 0 0", "-0.008 0.008", "260", "6.0");
        add_joint("probe_y", "slide", "0 1 0", "-0.008 0.008", "260", "6.0");
        add_joint("probe_z", "slide", "0 0 1", "-0.025 0.025", nullptr, "0.8");
        add_joint("probe_rx", "hinge", "1 0 0", "-0.45 0.45", "0.05", "0.004");
        add_joint("probe_ry", "hinge", "0 1 0", "-0.45 0.45", "0.05", "0.004");

        auto *flex = xml.NewElement("flexcomp");
        flex->SetAttribute("name", "soft_object");
        flex->SetAttribute("dof", "trilinear");
        flex->SetAttribute("radius", "0.0012");
        flex->SetAttribute("mass", "0.020");

        auto *elasticity = xml.NewElement("elasticity");
        if (object == "soft_bunny") {
            flex->SetAttribute("type", "mesh");
            flex->SetAttribute("file", "flex/bunny.obj");
            flex->SetAttribute("scale", "0.16 0.16 0.16");
            flex->SetAttribute("pos", "0.0027 0 -0.014");
            flex->SetAttribute("euler", "1.5708 0 0");
            flex->SetAttribute("dim", "2");
            flex->SetAttribute("rgba", "0.20 0.78 0.72 1");
            elasticity->SetAttribute("young", "2.5e4");
            elasticity->SetAttribute("poisson", "0.2");
            elasticity->SetAttribute("damping", "0.01");
            elasticity->SetAttribute("elastic2d", "none");
        }
        else if (object == "soft_sphere") {
            flex->SetAttribute("type", "ellipsoid");
            flex->SetAttribute("count", "6 6 6");
            flex->SetAttribute("spacing", "0.0034 0.0034 0.0034");
            flex->SetAttribute("pos", "0 0 -0.007");
            flex->SetAttribute("dim", "3");
            flex->SetAttribute("rgba", "0.95 0.55 0.25 1");
            elasticity->SetAttribute("young", "3.5e4");
            elasticity->SetAttribute("poisson", "0.3");
            elasticity->SetAttribute("damping", "0.01");
        }
        else if (object == "soft_cube") {
            flex->SetAttribute("type", "grid");
            flex->SetAttribute("count", "5 5 5");
            flex->SetAttribute("spacing", "0.0042 0.0042 0.0042");
            flex->SetAttribute("pos", "0 0 -0.007");
            flex->SetAttribute("dim", "3");
            flex->SetAttribute("rgba", "0.96 0.82 0.30 1");
            elasticity->SetAttribute("young", "3.5e4");
            elasticity->SetAttribute("poisson", "0.3");
            elasticity->SetAttribute("damping", "0.01");
        }
        else if (object == "soft_ellipsoid") {
            flex->SetAttribute("type", "ellipsoid");
            flex->SetAttribute("count", "7 5 4");
            flex->SetAttribute("spacing", "0.0036 0.0036 0.0036");
            flex->SetAttribute("pos", "0 0 -0.006");
            flex->SetAttribute("dim", "3");
            flex->SetAttribute("rgba", "0.65 0.48 0.92 1");
            elasticity->SetAttribute("young", "3.5e4");
            elasticity->SetAttribute("poisson", "0.3");
            elasticity->SetAttribute("damping", "0.01");
        }
        flex->InsertEndChild(elasticity);

        auto *contact = xml.NewElement("contact");
        contact->SetAttribute("selfcollide", "none");
        contact->SetAttribute("contype", "2");
        contact->SetAttribute("conaffinity", "2");
        contact->SetAttribute("condim", "4");
        contact->SetAttribute("friction", "1.0 0.05 0.05");
        contact->SetAttribute("solref", "0.004 1");
        contact->SetAttribute("solimp", "0.95 0.99 0.001");
        flex->InsertEndChild(contact);

        auto *pin = xml.NewElement("pin");
        pin->SetAttribute("id", "1 3 5 7");
        flex->InsertEndChild(pin);

        probe->InsertEndChild(flex);
        AddForceArrowMocap(xml, worldbody);
    }

    mjModel *LoadModel(const std::string& path, const std::string& object)
    {
        // 与 Python 一样，在编译模型之前选择压头或柔性体，保留 XML 中的安装和接触顺序。
        tinyxml2::XMLDocument xml;
        if (xml.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS)
            throw std::runtime_error("场景读取失败: " + std::string(xml.ErrorStr()));
        auto *root = xml.RootElement();
        auto *compiler = root->FirstChildElement("compiler");
        auto meshdir = (std::filesystem::path(path).parent_path() / compiler->Attribute("meshdir")).lexically_normal();
        compiler->SetAttribute("meshdir", meshdir.string().c_str());
        compiler->SetAttribute("texturedir", meshdir.string().c_str());

        // 恢复默认背景（移除深紫 skybox）与默认浅灰棋盘格地板配色
        if (auto *asset = root->FirstChildElement("asset")) {
            if (auto *sky = FindChildByNameAttr(asset, "texture", "violet_sky")) {
                asset->DeleteChild(sky);
            }
            if (auto *floor_tex = FindChildByNameAttr(asset, "texture", "checker_floor")) {
                floor_tex->SetAttribute("rgb1", "0.9 0.9 0.9");
                floor_tex->DeleteAttribute("rgb2");
            }
            if (auto *floor_mat = FindChildByNameAttr(asset, "material", "floor_mat")) {
                floor_mat->SetAttribute("reflectance", "0.05");
                floor_mat->DeleteAttribute("specular");
                floor_mat->DeleteAttribute("shininess");
            }
        }

        if (IsSoftObject(object)) {
            AddSoftProbe(xml, root, object);
        }
        else {
            auto *probe = FindChildByNameAttr(root->FirstChildElement("worldbody"), "body", "probe");
            if (!probe) throw std::runtime_error("场景缺少 probe 压头");
            if (object == "nut") {
                probe->DeleteChild(probe->FirstChildElement("geom"));
                for (auto *mesh = root->FirstChildElement("asset")->FirstChildElement("mesh");
                     mesh; mesh = mesh->NextSiblingElement("mesh")) {
                    const char *name = mesh->Attribute("name");
                    if (!name || !std::string(name).starts_with("probe_nut_hull")) continue;
                    auto *geom = xml.NewElement("geom");
                    geom->SetAttribute("name", name);
                    geom->SetAttribute("mesh", name);
                    geom->SetAttribute("class", "probe_nut");
                    probe->InsertEndChild(geom);
                }
            }
            else probe->FirstChildElement("geom")->SetAttribute("class", ("probe_" + object).c_str());

            std::string names;
            for (auto *geom = probe->FirstChildElement("geom"); geom; geom = geom->NextSiblingElement("geom")) {
                if (!names.empty()) names += ' ';
                names += geom->Attribute("name");
            }
            auto *rigid = FindChildByNameAttr(root->FirstChildElement("custom"), "text", "universa_rigid");
            if (!rigid) throw std::runtime_error("场景缺少 universa_rigid 配置");
            rigid->SetAttribute("data", names.c_str());
        }

        // 从内存加载选定的 XML；网格路径已转为绝对路径，可从任意目录运行。
        tinyxml2::XMLPrinter printer;
        xml.Print(&printer);
        mjVFS vfs;
        mj_defaultVFS(&vfs);
        int status = mj_addBufferVFS(&vfs, "universa_finger_selected.xml", printer.CStr(), printer.CStrSize());
        char error[1000] = "";
        mjModel *model = status == 0 ? mj_loadXML("universa_finger_selected.xml", &vfs, error, sizeof(error)) : nullptr;
        mj_deleteVFS(&vfs);
        if (!model) throw std::runtime_error(status ? "无法创建场景 XML 缓冲区" : "模型加载失败: " + std::string(error));
        return model;
    }

    void RunRigid(int sensor_adr, const CliOptions& opts)
    {
        int joint_id = mj_name2id(g_model, mjOBJ_JOINT, "probe_z");
        if (joint_id < 0) mju_error("模型缺少 probe_z 关节");
        int probe_dof = g_model->jnt_dofadr[joint_id];

        std::printf("按压对象: %s\n沿法线方向连续加压……\n\n", opts.object.c_str());
        std::fflush(stdout);

        double dt = g_model->opt.timestep;
        int max_steps = opts.headless ? static_cast<int>(std::llround((kRampTime + 1.0) / dt)) : -1;
        int k = 0;
        while (opts.headless || !glfwWindowShouldClose(g_window)) {
            double f                        = AppliedForce(g_data->time);
            g_data->qfrc_applied[probe_dof] = -f; // 沿 -Z 压向垫面
            mj_step(g_model, g_data);
            ++k;
            if (k % kDrawEvery == 0) {
                if (!opts.headless) Render();
                double sensed = mju_sum(g_data->sensordata + sensor_adr, kNumTaxels);
                std::printf("t=%6.2fs  applied=%6.2fN  sensed=%6.2fN\n", g_data->time, f, sensed);
                std::fflush(stdout);
            }
            if (max_steps > 0 && k >= max_steps) break;
        }
    }

    void RunSoft(int sensor_adr, const CliOptions& opts)
    {
        double dt = g_model->opt.timestep;
        int jx = mj_name2id(g_model, mjOBJ_JOINT, "probe_x");
        int jy = mj_name2id(g_model, mjOBJ_JOINT, "probe_y");
        int jz = mj_name2id(g_model, mjOBJ_JOINT, "probe_z");
        int probe_body = mj_name2id(g_model, mjOBJ_BODY, "probe");
        int arrow_body = mj_name2id(g_model, mjOBJ_BODY, "force_arrow");
        if (jx < 0 || jy < 0 || jz < 0 || probe_body < 0 || arrow_body < 0)
            mju_error("柔性体模型缺少 probe 关节或 force_arrow mocap");

        int dof_x = g_model->jnt_dofadr[jx];
        int dof_y = g_model->jnt_dofadr[jy];
        int dof_z = g_model->jnt_dofadr[jz];
        int qpos_z = g_model->jnt_qposadr[jz];
        int arrow_mocap = g_model->body_mocapid[arrow_body];
        double tip_offset_z = (opts.object == "soft_bunny") ? 0.008 : 0.004;

        std::printf("按压对象: %s\n法向稳态后恒定角速度变角度按压……\n\n", opts.object.c_str());
        std::fflush(stdout);

        auto update_arrow = [&](const mjtNum f_vec[3]) {
            mjtNum mag = mju_norm3(f_vec);
            if (mag < 0.05) {
                g_data->mocap_pos[3 * arrow_mocap + 0] = 0.035386;
                g_data->mocap_pos[3 * arrow_mocap + 1] = 0.015;
                g_data->mocap_pos[3 * arrow_mocap + 2] = -0.20;
                return;
            }
            mjtNum f_dir[3] = { f_vec[0] / mag, f_vec[1] / mag, f_vec[2] / mag };
            mjtNum quat[4];
            mju_quatZ2Vec(quat, f_dir);
            g_data->mocap_pos[3 * arrow_mocap + 0] = g_data->xpos[3 * probe_body + 0];
            g_data->mocap_pos[3 * arrow_mocap + 1] = g_data->xpos[3 * probe_body + 1];
            g_data->mocap_pos[3 * arrow_mocap + 2] = g_data->xpos[3 * probe_body + 2] + tip_offset_z;
            for (int q = 0; q < 4; ++q) g_data->mocap_quat[4 * arrow_mocap + q] = quat[q];
        };

        int k = 0;
        int cycle_idx = 0;
        double peak_sensed = 0.0;
        double sweep_sensed_min = std::numeric_limits<double>::infinity();
        double sweep_sensed_max = 0.0;

        auto step_force = [&](double f_mag, double tilt_deg, double azim_deg, const char *label, bool track_sweep) {
            if (!opts.headless && glfwWindowShouldClose(g_window)) return false;
            double tilt = tilt_deg * kPi / 180.0;
            double azim = azim_deg * kPi / 180.0;
            mjtNum f_vec[3] = {
                f_mag * std::sin(tilt) * std::cos(azim),
                f_mag * std::sin(tilt) * std::sin(azim),
                -f_mag * std::cos(tilt)
            };
            g_data->qfrc_applied[dof_x] = f_vec[0];
            g_data->qfrc_applied[dof_y] = f_vec[1];
            g_data->qfrc_applied[dof_z] = f_vec[2];
            update_arrow(f_vec);
            mj_step(g_model, g_data);
            ++k;

            const mjtNum *s = g_data->sensordata + sensor_adr;
            double sensed = mju_sum(s, kNumTaxels);
            if (!std::isfinite(sensed)) throw std::runtime_error("仿真出现非有限值");
            peak_sensed = std::max(peak_sensed, sensed);
            if (track_sweep) {
                sweep_sensed_min = std::min(sweep_sensed_min, sensed);
                sweep_sensed_max = std::max(sweep_sensed_max, sensed);
            }
            if (k % kDrawEvery == 0) {
                if (!opts.headless) Render();
                if (k % (kDrawEvery * 6) == 0) {
                    int active = 0;
                    for (int t = 0; t < kNumTaxels; ++t) {
                        if (s[t] > 0.01) ++active;
                    }
                    std::printf("t=%6.2fs [%s] |F|=%4.2fN tilt=%4.1fdeg azim=%5.1fdeg sensed=%5.2fN active=%2d/80\n",
                                g_data->time, label, f_mag, tilt_deg, azim_deg, sensed, active);
                    std::fflush(stdout);
                }
            }
            return true;
        };

        while (opts.headless || !glfwWindowShouldClose(g_window)) {
            ++cycle_idx;
            peak_sensed = 0.0;
            sweep_sensed_min = std::numeric_limits<double>::infinity();
            sweep_sensed_max = 0.0;

            int n_ramp = static_cast<int>(std::llround(kSoftRampTime / dt));
            for (int i = 0; i < n_ramp; ++i) {
                if (!step_force(kSoftFMax * (i + 1) / n_ramp, 0.0, 0.0, "NORMAL_RAMP", false)) return;
            }
            int n_stab = static_cast<int>(std::llround(kSoftStabilizeTime / dt));
            for (int i = 0; i < n_stab; ++i) {
                if (!step_force(kSoftFMax, 0.0, 0.0, "STABILIZE", false)) return;
            }
            int n_tilt = static_cast<int>(std::llround(kSoftTiltRampTime / dt));
            for (int i = 0; i < n_tilt; ++i) {
                if (!step_force(kSoftFMax, kSoftTiltMaxDeg * (i + 1) / n_tilt, 0.0, "TILT_UP", true)) return;
            }
            int n_sweep = static_cast<int>(std::llround(kSoftSweepTime / dt));
            for (int i = 0; i < n_sweep; ++i) {
                double azim_d = kSoftSweepOmegaDps * ((i + 1) * dt);
                if (!step_force(kSoftFMax, kSoftTiltMaxDeg, azim_d, "ANGLE_SWEEP", true)) return;
            }
            int n_ret = static_cast<int>(std::llround(0.4 / dt));
            for (int i = 0; i < n_ret; ++i) {
                double tilt_d = kSoftTiltMaxDeg * (1.0 - static_cast<double>(i + 1) / n_ret);
                if (!step_force(kSoftFMax, tilt_d, 360.0, "RETURN", false)) return;
            }
            int n_rel = static_cast<int>(std::llround(0.5 / dt));
            for (int i = 0; i < n_rel; ++i) {
                double f = kSoftFMax * (1.0 - static_cast<double>(i + 1) / n_rel);
                if (!step_force(f, 0.0, 0.0, "UNLOAD", false)) return;
            }
            int n_lift = static_cast<int>(std::llround(0.5 / dt));
            mjtNum zero_f[3] = { 0.0, 0.0, 0.0 };
            for (int i = 0; i < n_lift; ++i) {
                if (!opts.headless && glfwWindowShouldClose(g_window)) return;
                g_data->qfrc_applied[dof_x] = 0.0;
                g_data->qfrc_applied[dof_y] = 0.0;
                g_data->qfrc_applied[dof_z] = (g_data->qpos[qpos_z] < 0.004) ? 1.2 : 0.0;
                update_arrow(zero_f);
                mj_step(g_model, g_data);
                ++k;
                if (k % kDrawEvery == 0 && !opts.headless) Render();
            }

            std::printf("[cycle %d] peak_sensed=%.2fN  sweep_sensed=[%.2f, %.2f]N  PASS\n",
                        cycle_idx, peak_sensed, sweep_sensed_min, sweep_sensed_max);
            std::fflush(stdout);
            if (opts.headless && opts.cycles > 0 && cycle_idx >= opts.cycles) {
                if (peak_sensed < 0.3 || sweep_sensed_min < 0.2) {
                    throw std::runtime_error("柔性体变角度按压触觉异常");
                }
                break;
            }
        }
    }

} // namespace

static int RunSample(const CliOptions& opts)
{
    // 加载插件: 必须在加载模型之前做, 否则模型里的 <extension><plugin
    // plugin="tip.tactile.universa"/> 会解析失败。
    const char *so_env  = std::getenv("TIP_UNIVERSA_PLUGIN");
    std::string so_path = so_env ? so_env : std::string(TIP_LIB_DIR) + "/libtip_tactile_universa.so";
    mj_loadPluginLibrary(so_path.c_str());

    std::string model_path = std::string(TIP_REPO_ROOT) + "/samples/tip/scene/universa_finger.xml";
    g_model = LoadModel(model_path, opts.object);
    g_data = mj_makeData(g_model);

    int sensor_id = mj_name2id(g_model, mjOBJ_SENSOR, "finger_tactile");
    if (sensor_id < 0) mju_error("模型缺少 finger_tactile 传感器");
    int sensor_adr = g_model->sensor_adr[sensor_id];

    std::unique_ptr<tip::TactileRos2Publisher> ros2_pub;
    if (!opts.no_ros2) {
        ros2_pub = std::make_unique<tip::TactileRos2Publisher>(
            g_model, g_data,
            std::vector<tip::TactileTopic>{{ kRos2Topic, "finger_tactile", kRows, kCols }});
    }

    if (!opts.headless) {
        if (!glfwInit()) mju_error("GLFW 初始化失败");
        tip::SampleRenderer::PrepareWindowHints(g_render_cfg);
        std::string title = "universa_finger (" + opts.object + ")";
        g_window = glfwCreateWindow(1000, 800, title.c_str(), nullptr, nullptr);

        mjv_defaultFreeCamera(g_model, &g_cam);
        mjv_defaultOption(&g_opt);
        mjv_defaultScene(&g_scn);
        mjv_makeScene(g_model, &g_scn, 2000);
        g_renderer.Init(g_model, g_window, g_render_cfg);

        glfwSetMouseButtonCallback(g_window, MouseButton);
        glfwSetCursorPosCallback(g_window, MouseMove);
        glfwSetScrollCallback(g_window, Scroll);
    }

    if (IsSoftObject(opts.object)) {
        RunSoft(sensor_adr, opts);
    }
    else {
        RunRigid(sensor_adr, opts);
    }

    if (ros2_pub) ros2_pub->Stop();
    if (!opts.headless) {
        g_renderer.Cleanup();
        mjv_freeScene(&g_scn);
        glfwDestroyWindow(g_window);
        glfwTerminate();
    }
    mj_deleteData(g_data);
    mj_deleteModel(g_model);
    return EXIT_SUCCESS;
}

int main(int argc, char **argv)
{
    try {
        CliOptions opts = ParseArgs(argc, argv);
        if (opts.help) return EXIT_SUCCESS;
        g_render_cfg.Validate();
        return RunSample(opts);
    }
    catch (const std::invalid_argument& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 2;
    }
    catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return EXIT_FAILURE;
    }
}

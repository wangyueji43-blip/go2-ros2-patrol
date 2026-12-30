#include "viewer.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <cstdio>
#include <stdexcept>

Viewer::Viewer(const mjModel& model, bool external_command) : external_command_(external_command) {
    if (!glfwInit()) throw std::runtime_error("GLFW init failed; check WSLg DISPLAY");
    glfwWindowHint(GLFW_SAMPLES, 0);
    window_ = glfwCreateWindow(960, 640, "Go2 | ONNX Runtime", nullptr, nullptr);
    if (!window_) {
        glfwTerminate();
        throw std::runtime_error("GLFW window creation failed");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0);
    glfwSetInputMode(window_, GLFW_STICKY_KEYS, GLFW_TRUE);
    mjv_defaultCamera(&camera_);
    camera_.distance = 1.75;
    camera_.azimuth = 125;
    camera_.elevation = -22;
    mjv_defaultOption(&options_);
    mjv_defaultScene(&scene_);
    mjv_makeScene(&model, &scene_, 2000);
    scene_.flags[mjRND_SHADOW] = 0;
    scene_.flags[mjRND_REFLECTION] = 0;
    mjr_defaultContext(&context_);
    mjr_makeContext(&model, &context_, mjFONTSCALE_150);
    sample_start_ = next_frame_ = glfwGetTime();
}

Viewer::~Viewer() {
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
}

bool Viewer::poll(Command& cmd, bool& reset) {
    glfwPollEvents();
    auto held = [this](int key) { return glfwGetKey(window_, key) == GLFW_PRESS; };
    if (glfwWindowShouldClose(window_) || held(GLFW_KEY_ESCAPE)) return false;
    reset = held(GLFW_KEY_R);
    if (external_command_) {
        if (reset || held(GLFW_KEY_SPACE)) cmd = {};
        return true;
    }
    cmd = {1.f * held(GLFW_KEY_W) - .5f * held(GLFW_KEY_S),
           .5f * (held(GLFW_KEY_A) - held(GLFW_KEY_D)),
           1.f * (held(GLFW_KEY_Q) - held(GLFW_KEY_E))};
    if (reset || held(GLFW_KEY_SPACE) || !glfwGetWindowAttrib(window_, GLFW_FOCUSED))
        cmd = {};
    return true;
}

void Viewer::draw(const mjModel& model, mjData& data, const Command& cmd) {
    const double now = glfwGetTime();
    const double period = 4 * model.opt.timestep;
    simulated_ += period;
    if (now - sample_start_ >= 1.0) {
        rtf_ = simulated_ / (now - sample_start_);
        fps_ = frames_ / (now - sample_start_);
        frames_ = 0;
        simulated_ = 0;
        sample_start_ = now;
    }
    next_frame_ += period;
    if (now - next_frame_ > .15) next_frame_ = now + period;
    if (now >= next_frame_) return;
    mjrRect rect{};
    glfwGetFramebufferSize(window_, &rect.width, &rect.height);
    if (rect.width && rect.height) {
        camera_.lookat[0] = data.qpos[0];
        camera_.lookat[1] = data.qpos[1];
        camera_.lookat[2] = 0.24;
        mjv_updateScene(&model, &data, &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
        const double x = std::round(data.qpos[0] * 2) / 2;
        const double y = std::round(data.qpos[1] * 2) / 2;
        const float color[4] = {0.22f, 0.34f, 0.4f, 1.f};
        for (int i = -10; i <= 10 && scene_.ngeom + 2 <= scene_.maxgeom; ++i) {
            const mjtNum a[]{x + i * .5, y - 5, .001}, b[]{a[0], y + 5, .001};
            const mjtNum c[]{x - 5, y + i * .5, .001}, d[]{x + 5, c[1], .001};
            auto line = [&](const mjtNum* from, const mjtNum* to) {
                auto* g = &scene_.geoms[scene_.ngeom++];
                mjv_initGeom(g, mjGEOM_LINE, nullptr, nullptr, nullptr, color);
                mjv_connector(g, mjGEOM_LINE, 1, from, to);
            };
            line(a,b);
            line(c,d);
        }
        mjr_render(rect, &scene_, &context_);
        char info[160];
        mjtNum v[3];
        mju_mulMatTVec3(v, data.xmat + 9*mj_name2id(&model, mjOBJ_BODY, "base"), data.qvel);
        std::snprintf(info, sizeof(info), "Go2  %.2f s   RTF %.2fx   %.0f FPS\nTarget vx %.1f   vy %.1f   yaw %.1f\nBody vx %.2f   vy %.2f   yaw %.2f",
                      data.time, rtf_, fps_, cmd[0], cmd[1], cmd[2], v[0], v[1], data.qvel[5]);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, rect, info, nullptr, &context_);
        mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, rect,
                    external_command_ ? "ROS 2   /cmd_vel    Hold Space  Stop    R  Reset    Esc  Exit" :
                    "W/S  Forward/Back    A/D  Strafe    Q/E  Turn\nSpace  Stop    R  Reset    Esc  Exit", nullptr, &context_);
        glfwSwapBuffers(window_);
        ++frames_;
    }
    const double wait = next_frame_ - glfwGetTime();
    if (wait > 0) {
        double remaining = wait;
        while (remaining > 0 && !glfwWindowShouldClose(window_)) {
            glfwWaitEventsTimeout(remaining);
            remaining = next_frame_ - glfwGetTime();
        }
    }
}

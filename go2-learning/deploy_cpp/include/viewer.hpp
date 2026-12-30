#pragma once
#include "observation.hpp"

struct GLFWwindow;
class Viewer {
public:
    explicit Viewer(const mjModel& model, bool external_command = false);
    ~Viewer();
    Viewer(const Viewer&) = delete;
    Viewer& operator=(const Viewer&) = delete;
    bool poll(Command& cmd, bool& reset);
    void draw(const mjModel& model, mjData& data, const Command& cmd);
private:
    bool external_command_;
    GLFWwindow* window_{};
    mjvCamera camera_{};
    mjvOption options_{};
    mjvScene scene_{};
    mjrContext context_{};
    double next_frame_{};
    double sample_start_{};
    double simulated_{};
    double rtf_{};
    int frames_{};
    double fps_{};
};

#include <iostream>
#include <cmath>
#include <iomanip>
#include <memory>
#include <string>
#include <mujoco/mujoco.h>
#include <onnxruntime_cxx_api.h>
#include "policy.hpp"
#include "observation.hpp"
#include "viewer.hpp"

int main(int argc, char** argv) try {
    std::cout << "MuJoCo " << mj_versionString() << '\n';
    std::cout << "ONNX Runtime " << Ort::GetVersionString() << '\n';

    if (mj_version() != mjVERSION_HEADER) {
        std::cerr << "MuJoCo header/library version mismatch\n";
        return 1;
    }
    const std::string mode = argc == 4 ? argv[3] : "shadow";
    if (argc < 2 || argc > 4 ||
        (mode != "shadow" && mode != "stop" && mode != "forward" && mode != "view")) {
        std::cerr << "Usage: go2_deploy go2_flat.mjb [actor_static.onnx [shadow|stop|forward|view]]\n";
        return 2;
    }

    using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
    using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

    ModelPtr model(mj_loadModel(argv[1], nullptr), mj_deleteModel);

    if (!model || model->nkey < 1 || model->nq != 19 || model->nu != 12 ||
        model->jnt_type[0] != mjJNT_FREE) {
        std::cerr << "Expected Go2 scene with free base and initial keyframe\n";
        return 3;
    }

    DataPtr data(mj_makeData(model.get()), mj_deleteData);
    if (!data) return 4;

    mj_resetDataKeyframe(model.get(), data.get(), 0);
    mj_forward(model.get(), data.get());

    const double dt = model->opt.timestep;

    std::cout << "nq=" << model->nq << " nv=" << model->nv
              << " nu=" << model->nu << " dt=" << dt << '\n';
    std::cout << "initial z=" << data->qpos[2] << " joints:";
    for (int i = 7; i < model->nq; ++i) std::cout << ' ' << data->qpos[i];
    std::cout << '\n';

    std::unique_ptr<Policy> policy;
    if (argc >= 3) policy = std::make_unique<Policy>(argv[2]);
    Command cmd{mode == "forward" ? 1.0f : 0.0f, 0.0f, 0.0f};
    std::unique_ptr<Viewer> viewer;
    if (mode == "view") viewer = std::make_unique<Viewer>(*model);
    const bool closed_loop = mode != "shadow";
    if (closed_loop) {
        if (std::abs(dt - 0.005) > 1e-9) return 7;
        for (int i = 0; i < 12; ++i) {
            const int joint = model->actuator_trnid[2*i];
            if (joint != i+1 || model->jnt_qposadr[joint] != 7+i ||
                model->actuator_biasprm[mjNBIAS*i+1] >= 0)
                throw std::runtime_error("Expected ordered Go2 position actuators");
        }
        std::cout << "mode=" << mode << " target vx=" << cmd[0] << " m/s\n";
    }
    double start_x = 0;
    Action last_action{};
    int predictions = 0;
    const int interval = std::lround(0.5 / dt);

    if (interval < 1) return 5;
    for (int step = 1; viewer || step <= 6 * interval; ++step) {
        if (policy && (step - 1) % 4 == 0) {
            if (viewer) {
                bool reset = false;
                if (!viewer->poll(cmd, reset)) break;
                if (reset) {
                    mj_resetDataKeyframe(model.get(), data.get(), 0);
                    last_action = {};
                }
            }
            mj_forward(model.get(), data.get());
            const auto obs = build_observation(*model, *data, cmd, last_action);
            const auto action = policy->predict(obs);
            if (closed_loop) {
                for (int i = 0; i < 12; ++i) {
                    data->ctrl[i] = model->key_qpos[7+i] + 0.25 * action[i];
                }
                last_action = action;
            }
            if (!closed_loop && (step == 1 || step == 101)) {
                std::cout << std::defaultfloat << std::setprecision(9)
                          << "Observation t=" << data->time;
                for (float v : obs) std::cout << ' ' << v;
                std::cout << "\nActor:";
                for (float v : action) std::cout << ' ' << v;
                std::cout << '\n';
            }
            ++predictions;
        }
        mj_step(model.get(), data.get());
        if (viewer && step % 4 == 0) {
            mj_forward(model.get(), data.get());
            viewer->draw(*model, *data, cmd);
        }
        if (step == 2 * interval) start_x = data->qpos[0];
        if (!viewer && step % interval == 0) {
            mj_forward(model.get(), data.get());
            std::cout << std::fixed << std::setprecision(2) << "t=" << data->time
                      << std::setprecision(8) << " z=" << data->qpos[2]
                      << " ncon=" << data->ncon;
            if (closed_loop) std::cout << " x=" << data->qpos[0] << " vx=" << data->qvel[0];
            std::cout << '\n';
        }
    }

    if (policy) std::cout << "Predictions: " << predictions << '\n';
    if (closed_loop && !viewer)
        std::cout << "Mean world vx (1-3 s): " << (data->qpos[0]-start_x)/2 << " m/s\n";

    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 6;
}

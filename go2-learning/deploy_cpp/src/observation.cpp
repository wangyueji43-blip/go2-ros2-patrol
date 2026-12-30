#include "observation.hpp"
#include <cmath>
#include <stdexcept>

Observation build_observation(const mjModel& model, const mjData& data,
                              const Command& cmd, const Action& last_action) {
    Observation obs{};
    const int imu = mj_name2id(&model, mjOBJ_SENSOR, "imu_ang_vel");
    const int base = mj_name2id(&model, mjOBJ_BODY, "base");
    if (imu < 0 || base < 0 || model.sensor_dim[imu] != 3 ||
        model.nq != 19 || model.nv != 18 || model.nkey < 1)
        throw std::runtime_error("Unexpected Go2 observation layout");

    const int adr = model.sensor_adr[imu];
    const mjtNum down[3] = {0, 0, -1};
    mjtNum gravity[3];
    mju_mulMatTVec3(gravity, data.xmat + 9 * base, down);
    for (int i = 0; i < 3; ++i) {
        obs[i] = data.sensordata[adr + i];
        obs[3 + i] = gravity[i];
        obs[6 + i] = cmd[i];
    }
    if (std::hypot(cmd[0], cmd[1]) + std::abs(cmd[2]) > 0.1f) {
        const double angle = 2 * mjPI * std::fmod(data.time, 0.6) / 0.6;
        obs[9] = std::sin(angle);
        obs[10] = std::cos(angle);
    }
    for (int i = 0; i < 12; ++i) {
        obs[11 + i] = data.qpos[7 + i] - model.key_qpos[7 + i];
        obs[23 + i] = data.qvel[6 + i] - model.key_qvel[6 + i];
        obs[35 + i] = last_action[i];
    }
    return obs;
}

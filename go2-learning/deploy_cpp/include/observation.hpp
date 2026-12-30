#pragma once
#include <mujoco/mujoco.h>
#include "policy.hpp"

using Command = std::array<float, 3>;
Observation build_observation(const mjModel& model, const mjData& data,
                              const Command& cmd, const Action& last_action);

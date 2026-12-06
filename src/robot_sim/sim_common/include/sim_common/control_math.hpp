#pragma once

#include <algorithm>

#include "mj_sim/MotorSpec.h"

namespace sim_common {

// Unified joint torque computation path, shared by the quadruped/humanoid simulations:
//   1. feedforward + PD computes the demanded torque (outputs 0 directly when enabled=false);
//   2. clamp to the motor peak torque range [-spec.max_torque, spec.max_torque];
//   3. apply the motor TN curve as a velocity-dependent physical limit.
//
// The limit comes from MotorSpec's max_torque (an intrinsic physical quantity of each motor type), no longer read from
// the actuator ctrlrange in the MuJoCo XML, so both kinds of simulation compute torque in exactly the same way.
inline double ComputeJointTorque(
    const motor_spec::MotorSpec& spec,
    bool enabled,
    double effort, double kp, double kd,
    double target_position, double current_position,
    double target_velocity, double current_velocity) {
  if (!enabled) {
    return 0.0;
  }

  const double torque = std::clamp(
      effort + kp * (target_position - current_position) +
          kd * (target_velocity - current_velocity),
      -spec.max_torque, spec.max_torque);
  return motor_spec::clampTorque(spec, current_velocity, torque);
}

}  // namespace sim_common

#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sim_common {

// Converts a rotation quaternion into ZYX intrinsic Euler angles, returning {roll, pitch, yaw} (radians).
// The original quadruped sim package returned {roll,pitch,yaw}, the humanoid package {yaw,pitch,roll};
// both mapped to exactly the same NavAll fields through their own consumption paths, so here they are unified on the quadruped version's
// math (including the gimbal-lock branch), and all consumers read it as {roll,pitch,yaw}.
inline Eigen::Vector3d QuaternionToEulerRPY(const Eigen::Quaterniond& quaternion) {
  const Eigen::Matrix3d rotation = quaternion.normalized().toRotationMatrix();
  const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));

  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(std::cos(pitch)) > 1.0e-8) {
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    roll = std::atan2(-rotation(1, 2), rotation(1, 1));
  }
  return {roll, pitch, yaw};
}

}  // namespace sim_common

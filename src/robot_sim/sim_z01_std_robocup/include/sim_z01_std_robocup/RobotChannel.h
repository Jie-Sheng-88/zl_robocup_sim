#ifndef SIMZ01STDROBOCUP_ROBOTCHANNEL_H
#define SIMZ01STDROBOCUP_ROBOTCHANNEL_H

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

#include "mj_sim/MotorSpec.h"
#include "mj_sim/MujocoSimBase.h"  // mj::Simulate (depth camera slot API)
#include "sim_common/MjInterface.hpp"
#include "sim_common/RobotRosChannel.hpp"
#include "sim_common/SimRosNodeBase.hpp"
#include "sim_z01_std_robocup/RobotModelSpec.h"

namespace sim_z01_std_robocup {

// Spawn/reset pose of one robot (world frame).
struct SpawnPose {
  double x{0.0};
  double y{0.0};
  double z{1.0};
  double yaw{0.0};
};

struct RobotChannelOptions {
  sim_common::SimRosNodeOptions ros;    // node name / topic prefix / control joint names / layout / status message
  sim_common::MjInterfaceConfig mj_config;  // names already carry the robot_0X_ prefix
  // Initial joint angles (control joint order, 29). Empty = all 0.
  // Used at initialization (InitRobotState) and on /reload_*; /reset_* does not touch joints.
  std::vector<double> initial_joint_positions;
  std::int64_t state_publish_period_us{5000};  // JointStates/IMU publish tick
  std::int64_t camera_period_us{33333};        // depth camera publish period (0 = off)
  // Upper bound the physics thread waits for a depth frame. 0 = asynchronous (recommended): this round only requests, the next round fetches and publishes,
  // so the physics thread never blocks because of 6 cameras.
  std::int64_t depthcam_wait_us{0};
  // Error injection (sensor errors + actuation delay). One per robot, with the seed derived from spec.index,
  // so the 6 robots all have different zero offsets / IMU biases.
  sim_common::SimErrorOptions errors{};
  // robocup_sim multi-robot patch: false = not on the field. That robot publishes no state/camera and accepts no control,
  // and is Park()-ed off the field by the main node every physics step.
  bool active{true};
};

// RobotChannel = MuJoCo binding of one robot in the model + one set of ROS topics.
//
// Threading convention:
//   - ComputeControl / PublishTick / CameraTick / ApplyPose may only be called from the physics thread;
//   - on the ROS side only subscription callbacks and the DriverStatus timer run on the executor thread; they only enqueue/set bits.
class RobotChannel {
 public:
  RobotChannel(const RobotModelSpec& spec, const RobotChannelOptions& opts,
               const rclcpp::NodeOptions& node_options);
  ~RobotChannel() = default;

  // First step after model load: build the MuJoCo name->index mapping and cache the base addresses.
  // Must be called before InitRobotState (the initial pose writes qpos by MuJoCo name).
  bool LoadModel(mjModel* model);

  // Depth camera slot and camera_info (needs mj::Simulate, i.e. must be called after sim_->Load).
  bool ConfigureCamera(const mjModel* model, mj::Simulate* sim);

  // Every sim step: read the current state + consume the latest command + write d->ctrl (feedforward + PD + motor limits).
  void ComputeControl(const mjModel* model, mjData* data);

  // Apply the delay to this robot's actuators (called per robot in a loop by the main node's PostComputeControl).
  void ApplyTorqueDelay(mjData* data);

  // Publish JointStates/IMU at the state_publish_period_us tick.
  // time_reset: sim time was reset/realigned (decided by the main node via sync_sim).
  void PublishTick(const mjData* data, std::int64_t time_us, bool time_reset);

  // Request and publish depth camera images at the camera_period_us tick.
  void CameraTick(std::int64_t time_us, bool time_reset);

  // Startup initialization: base pose + joint angles (initial_joint_positions) + joint velocities zeroed.
  // Does not touch the command cache (it is empty at startup anyway).
  void ApplyPose(mjData* data, const SpawnPose& pose);

  // /reload_*: **full reload to the initial state** -- base pose + joint angles back to initial_joint_positions
  // + joint/base velocities zeroed + command cache cleared (joint torques back to the initial 0/disabled).
  void ReloadToInitial(mjData* data, const SpawnPose& pose);

  // /reset_*: only moves the base to the field side (position + heading + **base** velocity zeroed);
  // joint angles, joint velocities and joint torques (command cache) all stay unchanged, so the control side can continue seamlessly.
  // Returns false if the base address is invalid (not initialized / name mismatch).
  bool ResetBase(mjData* data, const SpawnPose& pose);

  // robocup_sim multi-robot patch: freeze a robot not on the field below the field (z=-20), zero the base/joint
  // velocities and actuator outputs. Called every physics step; the first call clears the command cache.
  void Park(mjData* data);
  bool active() const { return opts_.active; }

  // After a reset, publish immediately on the next tick (so upper layers see the new state right away).
  void ForcePublishNextTick() {
    next_pub_time_us_ = -1;
    next_cam_time_us_ = -1;
  }

  const RobotModelSpec& spec() const { return spec_; }
  int index() const { return spec_.index; }
  int team() const { return spec_.team(); }
  int base_body_id() const { return mj_interface_.GetBaseBodyId(); }
  int depth_camera_slot() const { return depth_slot_; }
  bool ready() const { return ready_; }
  sim_common::MjInterface& mj_interface() { return mj_interface_; }
  sim_common::RobotRosChannel& ros() { return *ros_; }
  // This robot's ROS node (the main node adds it to the shared executor).
  std::shared_ptr<rclcpp::Node> node() const { return ros_; }

  // Current horizontal base position (used for spawn-point collision avoidance).
  Eigen::Vector2d BaseXy(const mjData* data) const;

 private:
  void PublishDepthCameraFrame();

  RobotModelSpec spec_;
  RobotChannelOptions opts_;
  sim_common::MjInterface mj_interface_;
  // Error injection: drawn once at load by opts_.errors.seed + spec_.index; unchanged after Reload.
  sim_common::SimErrorModel error_model_;
  std::shared_ptr<sim_common::RobotRosChannel> ros_;
  std::vector<motor_spec::MotorSpec> motor_specs_;  // aligned with the spec's 29 joints

  mj::Simulate* sim_{nullptr};
  const mjModel* model_{nullptr};  // valid after LoadModel (reload needs nv)
  bool ready_{false};
  int depth_slot_{-1};
  unsigned int last_depth_frame_{0};
  std::vector<unsigned char> depth_rgb_buf_;
  std::vector<float> depth_buf_;
  int depth_width_{0};
  int depth_height_{0};

  // The state vector convention matches robot_header's SystemQ/SystemDq/SystemTau:
  // the first 7 entries of q are the base pose, joints start at 7; the first 6 entries of dq/tau are base velocity/angular velocity.
  Eigen::VectorXd q_rel_;
  Eigen::VectorXd dq_rel_;
  Eigen::VectorXd tau_rel_;
  Eigen::Vector3d acc_{Eigen::Vector3d::Zero()};

  // The published snapshot (q_rel_ after errors.feedback_*), kept separate from q_rel_:
  // q_rel_ is the PD loop input; modifying it in place would make the control loop see the lag too. PublishImuFrame still uses fresh values.
  Eigen::VectorXd q_pub_;
  Eigen::VectorXd dq_pub_;
  Eigen::VectorXd tau_pub_;

  std::int64_t next_pub_time_us_{0};
  std::int64_t next_cam_time_us_{0};
  bool parked_{false};
};

}  // namespace sim_z01_std_robocup

#endif  // SIMZ01STDROBOCUP_ROBOTCHANNEL_H

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "mj_sim/MujocoSimBase.h"
#include "sim_common/MjInterface.hpp"
#include "sim_common/SimRosNodeBase.hpp"

namespace sim_common {

// Common construction parameters for sim nodes. Model-independent parts (lifecycle/topics/timing) are handled by SimNodeBase;
// robot-specific logic (motor table, controller, additional scene) stays in derived classes.
struct SimNodeOptions {
  SimRosNodeOptions ros;  // node name, joint name list, JointStates layout, status message
  // Initial joint positions (control-name order). Empty = all joints start at 0 (humanoid path);
  // non-empty = set by name and zero the velocities (quadruped path).
  std::vector<double> initial_joint_positions;
  MjInterfaceConfig mj_config;
};

// SimNodeBase = MujocoSimBase (physics/render lifecycle) + SimRosNodeBase (ROS communication layer).
//
// Already implemented by the base classes: Start/RunRosExecutor/executor thread boilerplate, initial pose, model interface
// initialization, tracking camera (including depth camera), 200 Hz JointStates/NavAll publish timing,
// camera image publishing. Derived classes only need to implement ComputeControl() (writes d->ctrl every sim step),
// and override HandleInterfaceReady() (extra lookups after model load) and
// PublishExtra() (extra publishing inside the 200 Hz publish block, e.g. the ball target point) as needed.
class SimNodeBase : public MujocoSimBase, public SimRosNodeBase {
 public:
  SimNodeBase(const SimNodeOptions& opts,
              const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());
  ~SimNodeBase() override;

  // Starts the ROS executor thread separately; must be called after std::make_shared,
  // to ensure enable_shared_from_this is ready.
  void Start();

 protected:
  // MuJoCo lifecycle hooks: implemented by the base class.
  void InitRobotState(mjData* d) override;
  void InitInterface() override;
  void InitCamera() override;
  void Cleanup() override;
  void ExchangeMessages(double sync_sim) override;
  // Single post-processing point after d->ctrl is written each step: applies the errors.delay_ms actuation delay.
  void PostComputeControl(const mjModel* m, mjData* d) override;

  // MuJoCo control callback: writes d->ctrl every sim step from the cached joint commands.
  // Control laws differ a lot between robots (motor table/limits/consumption path), so they are left to derived classes.
  void ComputeControl(const mjModel* m, mjData* d) override = 0;

  // Called after InitDataHandle succeeds (parallel's ball lookup goes here).
  virtual void HandleInterfaceReady() {}
  // Called inside the 200 Hz publish block after IMU publishing (parallel's ball target point publishing goes here).
  virtual void PublishExtra(const mjData* d) {}

  MjInterface mj_interface_;
  bool interface_ready_{false};
  // Error injection: options come from the YAML errors.*, model is initialized in InitInterface() from the model
  // load result (runs again on both initial load and GUI Reload).
  SimErrorOptions error_options_{};
  SimErrorModel error_model_;
  // State vector convention (consistent with robot_header's SystemQ/SystemDq/SystemTau):
  // the first 7 entries of q are the base pose, joints start at 7; the first 6 entries of dq/tau are base velocity/angular velocity.
  Eigen::VectorXd q_rel_;
  Eigen::VectorXd dq_rel_;
  Eigen::VectorXd tau_rel_;
  Eigen::Vector3d acc_ = Eigen::Vector3d::Zero();

  // The published snapshot (q_rel_ after errors.feedback_* sample-and-hold/delay).
  // Must be kept separate from q_rel_: q_rel_ is the input of the PD loop; modifying it in place would make the control loop see the lag too.
  // FillImu still uses the fresh q_rel_/dq_rel_ -- on the real robot, IMU and joint feedback are two independent sensors.
  Eigen::VectorXd q_pub_;
  Eigen::VectorXd dq_pub_;
  Eigen::VectorXd tau_pub_;

  // Physical-quantity injection (publish actions and message objects are in the SimRosNodeBase communication layer):
  // FillJointStates/FillImu write the MuJoCo state into the communication layer's message objects, then the caller calls
  // SimRosNodeBase's Publish* to send them; PrepareCameraInfo uses the model camera parameters to
  // fill the communication layer's camera_info_msg_.
  void FillJointStates();
  void FillImu();
  void PrepareCameraInfo();
  // Request depth camera rendering and publish RGB/depth images at the camera period.
  void PublishDepthCamera();

 private:
  void RunRosExecutor();
  void InitTrackingCamera(int base_id);
  void InitDepthCamera();

  SimNodeOptions opts_;
  // Tunable parameters (from each sim package's own config YAML):
  // base_z_ — initial base height; camera_distance_/azimuth_/elevation_ — camera geometry;
  // camera_index_ — initial window camera (0 free / 1 track base / >=2 fixed camera);
  // state_publish_period_us_ — JointStates/IMU publish tick (about 200 Hz).
  double base_z_{1.0};
  double camera_distance_{3.0};
  double camera_azimuth_{145.0};
  double camera_elevation_{-20.0};
  int camera_index_{1};
  std::int64_t state_publish_period_us_{5000};

  std::thread ros_spin_thread_;
  // Weak reference used to wind down the executor thread (see the explanation in RunRosExecutor).
  std::weak_ptr<rclcpp::Node> weak_self_;
  std::atomic<bool> ros_spin_running_{false};
  rclcpp::executors::SingleThreadedExecutor executor_;
  // For tests/diagnostics: reset the simulation to the initial pose set by InitRobotState.
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  std::int64_t next_pub_time_us_{0};
  std::int64_t next_cam_pub_time_us_{0};

  // The depth camera uses mj::Simulate's slot API (multi-robot simulation assigns slots per robot):
  // single-robot simulation always uses slot 0; the buffer is owned by this class and the previous frame is reused on timeout.
  int depth_camera_slot_{-1};
  unsigned int last_depth_frame_{0};
  // Scene snapshot time of the most recent depth frame (system clock seconds); unchanged when reused on timeout.
  double last_depth_stamp_sec_{0.0};
  std::vector<unsigned char> depth_rgb_buf_;
  std::vector<float> depth_buf_;
  int depth_width_{0};
  int depth_height_{0};
};

}  // namespace sim_common

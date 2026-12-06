#ifndef SIMZ01STDROBOCUP_SIMZ01STDROBOCUP_H
#define SIMZ01STDROBOCUP_SIMZ01STDROBOCUP_H

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "mj_sim/MujocoSimBase.h"
#include "sim_z01_std_robocup/RobotChannel.h"
#include "sim_z01_std_robocup/RobotModelSpec.h"
#include "sim_z01_std_robocup/SimRosExecutor.h"

namespace sim_z01_std_robocup {

// SimZ01StdRobocup is the RoboCup multi-robot simulation node: **one process, one MuJoCo window**,
// with 6 Z01_std_parallel_ankle robots + a soccer field + two goals + a ball at the center spot in the model.
//
// Why it must be a single sim instance: mjcb_control is a global function pointer and
// MujocoSimBase::controller_instance_ is static, so one process can only have one sim instance;
// the torque computation of the 6 robots is done in a loop within the same ComputeControl.
//
// ROS side: 1 main node (parameters, global ball/goal topics, reload/reset services) + 6 robot nodes
// (each with its own set of /robot_0X/* topics), sharing one SingleThreadedExecutor.
//
// Topic/service interface (see the package README for details):
//   /robot_0X/{control/hardware_commands, driver/joint_states, driver/status,
//              imu/nav_all, camera/*}
//   /sim/{ball_pose, ball_twist, goal_team_a, goal_team_b,
//         set_ball_pose, set_ball_twist, ball_preview}
//   /reload_robot_01..06, /reload_all_robot (full reload to the initial state)
//   /reset_robot_01..06, /reset_all_robot (only moves the base; joint state unchanged)
//   /reset_ball (ball reset) -- all std_srvs/Trigger
class SimZ01StdRobocup : public MujocoSimBase {
 public:
  explicit SimZ01StdRobocup(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~SimZ01StdRobocup() override;

  // Called after std::make_shared (consistent with the SimNodeBase::Start convention).
  void Start();

 protected:
  void InitRobotState(mjData* d) override;
  void InitInterface() override;
  void InitCamera() override;
  void ComputeControl(const mjModel* m, mjData* d) override;
  // Single post-processing point after d->ctrl is written each step: each of the 6 robots applies the errors.delay_ms actuation delay.
  void PostComputeControl(const mjModel* m, mjData* d) override;
  void ExchangeMessages(double sync_sim) override;
  void Cleanup() override;

 private:
  // ---- Parameters and initialization ----
  void DeclareParameters();
  void CreateRobotChannels();
  bool LookupSceneObjects();

  // ---- Reload / reset ----
  // Run on the physics thread (ROS callbacks only set atomic request bits), to avoid modifying mjData across threads.
  // /reload_*: fully back to the initial state (base pose + joint angles + velocities zeroed + command cache cleared);
  // /reset_*: only moves the base (position/heading/base velocity); joint angles/velocities/torques stay unchanged.
  void ApplyPendingRequests(mjData* d);
  SpawnPose SampleSpawn(int index, const std::vector<Eigen::Vector2d>& teammates);
  void ApplyBallPose(mjData* d, const double* xyz);
  void ApplyBallTwist(mjData* d, const double* vxyz);

  // ---- Publishing ----
  void PublishTick(const mjData* d, std::int64_t time_us, bool time_reset);
  void PublishGoals();
  void CheckCapacity(const mjData* d);

  // ---- Service callbacks (executor thread, only set bits) ----
  void HandleReloadRobot(int index, const std_srvs::srv::Trigger::Request::SharedPtr& req,
                         std_srvs::srv::Trigger::Response::SharedPtr res);
  void HandleReloadAll(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                       std_srvs::srv::Trigger::Response::SharedPtr res);
  void HandleResetRobot(int index, const std_srvs::srv::Trigger::Request::SharedPtr& req,
                        std_srvs::srv::Trigger::Response::SharedPtr res);
  void HandleResetAll(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                      std_srvs::srv::Trigger::Response::SharedPtr res);
  void HandleResetBall(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                       std_srvs::srv::Trigger::Response::SharedPtr res);
  void HandleSetBallPose(const geometry_msgs::msg::Point::SharedPtr msg);
  void HandleSetBallTwist(const geometry_msgs::msg::Vector3::SharedPtr msg);
  void HandleBallPreview(const geometry_msgs::msg::Point::SharedPtr msg);

  std::string StatusMessage(bool reload, uint32_t robot_mask, bool ball_reset) const;

  // ---- ROS ----
  // Member declaration order is the reverse of destruction order: executor_ must be destroyed before the nodes it holds,
  // so master_node_/robots_ are declared before executor_.
  std::shared_ptr<rclcpp::Node> master_node_;
  std::array<std::unique_ptr<RobotChannel>, RobotModelSpec::kRobotCount> robots_;
  std::unique_ptr<SimRosExecutor> executor_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr ball_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr ball_twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr goal_team_a_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr goal_team_b_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr set_ball_pose_sub_;
  // /sim/set_robot_pose_0N (Pose2D, world frame) moves that robot's base there, standing (like /reset_*).
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr> set_robot_pose_subs_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr set_ball_twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr ball_preview_sub_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> reload_robot_srvs_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_all_srv_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> reset_robot_srvs_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_all_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_ball_srv_;
  rclcpp::TimerBase::SharedPtr goal_pub_timer_;

  // ---- Scene object indices ----
  int ball_body_id_{-1};
  int ball_qpos_adr_{-1};
  int ball_dof_adr_{-1};
  int ball_preview_mocap_id_{-1};
  double goal_world_pos_[2][3] = {{0.0, 0.0, 0.11}, {0.0, 0.0, 0.11}};  // [0]=team A's attacking goal

  // ---- Parameters ----
  // Error injection (sensor errors + actuation delay): declared on the main node and injected into each robot.
  sim_common::SimErrorOptions error_options_{};
  std::vector<double> initial_joint_positions_;
  std::vector<int64_t> camera_period_us_list_;
  // [width, height] for every robot camera; [0, 0] keeps the MJCF resolution (64x36).
  std::vector<int64_t> camera_resolution_;
  // robocup_sim 多机补丁：robot_01..06 是否上场（false 的台被冻结到场外）。
  std::array<bool, RobotModelSpec::kRobotCount> active_mask_{{true, true, true, true, true, true}};
  double base_z_{1.0};
  double ball_spawn_[3] = {0.0, 0.0, 0.11};
  double camera_distance_{16.0};
  double camera_azimuth_{90.0};
  double camera_elevation_{-35.0};
  double camera_lookat_z_{0.5};
  double sideline_margin_{0.7};
  double team_a_x_range_[2] = {0.5, 6.5};
  double team_b_x_range_[2] = {-6.5, -0.5};
  double min_teammate_distance_{1.0};
  int spawn_max_attempts_{50};
  int track_robot_index_{0};
  std::int64_t depthcam_wait_us_{0};
  std::int64_t state_publish_period_us_{5000};
  // Field half-width/half-height (consistent with soccer_field.xml): sidelines at y=±4.5.
  static constexpr double kSidelineY = 4.5;

  // ---- Runtime state ----
  bool interface_ready_{false};
  std::int64_t next_ball_pub_time_us_{0};
  std::int64_t next_capacity_check_us_{0};
  std::mt19937 rng_;

  // Requests from ROS -> physics thread (atomics only; the physics thread consumes them in ExchangeMessages).
  std::atomic<std::uint32_t> reload_robot_mask_{0};
  std::atomic<std::uint32_t> reset_robot_mask_{0};
  std::atomic<bool> reset_ball_pending_{false};
  std::atomic<bool> ball_pose_pending_{false};
  std::array<std::atomic<double>, 3> ball_pose_req_{};
  std::atomic<bool> ball_twist_pending_{false};
  std::array<std::atomic<double>, 3> ball_twist_req_{};
  std::atomic<bool> ball_preview_pending_{false};
  std::array<std::atomic<double>, 3> ball_preview_req_{};
  std::atomic<std::uint32_t> robot_pose_mask_{0};
  std::array<std::array<std::atomic<double>, 3>, RobotModelSpec::kRobotCount> robot_pose_req_{};
};

}  // namespace sim_z01_std_robocup

#endif  // SIMZ01STDROBOCUP_SIMZ01STDROBOCUP_H

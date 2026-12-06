#include "sim_z01_std_robocup/SimZ01StdRobocup.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <sstream>
#include <stdexcept>

#include "sim_common/SimRuntimeOptions.hpp"

using namespace std::placeholders;

namespace sim_z01_std_robocup {
namespace {

// Fallback goal coordinates when idle/resetting (only used when they can't be read from the model).
constexpr double kGoalOppositeX = 7.02;
constexpr double kGoalSelfX = -7.02;
// Goal "mouth" height: consistent with football_player's target_destination convention.
constexpr double kGoalPublishZ = 0.11;
// Window camera presets in tracking mode (overview mode uses the camera_* parameters from the config).
constexpr double kTrackCameraDistance = 4.0;
constexpr double kTrackCameraAzimuth = 145.0;
constexpr double kTrackCameraElevation = -20.0;
// Capacity self-check interval and ball state publish tick.
constexpr std::int64_t kCapacityCheckIntervalUs = 1000000;

std::string DescribeRequest(uint32_t robot_mask, bool ball_reset) {
  std::ostringstream out;
  out << "accepted:";
  if (robot_mask != 0) {
    out << " robots=[";
    bool first = true;
    for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
      if ((robot_mask & (1u << i)) == 0) {
        continue;
      }
      out << (first ? "" : ",") << "robot_0" << (i + 1);
      first = false;
    }
    out << "]";
  }
  if (ball_reset) {
    out << " ball";
  }
  return out.str();
}

}  // namespace

SimZ01StdRobocup::SimZ01StdRobocup(const rclcpp::NodeOptions& options)
    : rng_(std::random_device{}()) {
  // One consistency self-check against the generated header: a mistyped prefix / renamed template is exposed right here.
  ValidateAgainstGeneratedHeader();

  master_node_ = std::make_shared<rclcpp::Node>("sim_z01_std_robocup", options);
  DeclareParameters();
  // viewer.gpu_offload must be applied before GLFW/GLX is created; this is earlier than Start()/Run().
  // In headless mode no window is created, so skip the PRIME offload environment variables and logs.
  if (!MujocoSimBase::DetectHeadlessMode()) {
    ::ApplyGpuOffloadEnvironment(viewer_options_);
  }
  CreateRobotChannels();

  // ---- Global (world frame) ball and goal topics: objective quantities shared by the 6 robots ----
  ball_pose_pub_ = master_node_->create_publisher<geometry_msgs::msg::Point>("/sim/ball_pose", 10);
  ball_twist_pub_ =
      master_node_->create_publisher<geometry_msgs::msg::Vector3>("/sim/ball_twist", 10);
  goal_team_a_pub_ =
      master_node_->create_publisher<geometry_msgs::msg::Point>("/sim/goal_team_a", 10);
  goal_team_b_pub_ =
      master_node_->create_publisher<geometry_msgs::msg::Point>("/sim/goal_team_b", 10);

  set_ball_pose_sub_ = master_node_->create_subscription<geometry_msgs::msg::Point>(
      "/sim/set_ball_pose", 10, std::bind(&SimZ01StdRobocup::HandleSetBallPose, this, _1));
  set_ball_twist_sub_ = master_node_->create_subscription<geometry_msgs::msg::Vector3>(
      "/sim/set_ball_twist", 10, std::bind(&SimZ01StdRobocup::HandleSetBallTwist, this, _1));
  ball_preview_sub_ = master_node_->create_subscription<geometry_msgs::msg::Point>(
      "/sim/ball_preview", 10, std::bind(&SimZ01StdRobocup::HandleBallPreview, this, _1));

  // Place a robot at a chosen world pose (x, y, theta), e.g. for test setups; applied in the physics thread.
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    set_robot_pose_subs_.push_back(master_node_->create_subscription<geometry_msgs::msg::Pose2D>(
        "/sim/set_robot_pose_0" + std::to_string(i + 1), 10,
        [this, i](const geometry_msgs::msg::Pose2D::SharedPtr msg) {
          robot_pose_req_[i][0].store(msg->x, std::memory_order_relaxed);
          robot_pose_req_[i][1].store(msg->y, std::memory_order_relaxed);
          robot_pose_req_[i][2].store(msg->theta, std::memory_order_relaxed);
          robot_pose_mask_.fetch_or(1u << i, std::memory_order_acq_rel);
        }));
  }

  // ---- 重载 / 复位服务：回调只置原子请求位，真正的 qpos 写入在物理线程完成 ----
  reload_robot_srvs_.resize(RobotModelSpec::kRobotCount);
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    const std::string name = "/reload_robot_0" + std::to_string(i + 1);
    reload_robot_srvs_[i] = master_node_->create_service<std_srvs::srv::Trigger>(
        name, [this, i](const std_srvs::srv::Trigger::Request::SharedPtr& req,
                        std_srvs::srv::Trigger::Response::SharedPtr res) {
          HandleReloadRobot(i, req, res);
        });
  }
  reload_all_srv_ = master_node_->create_service<std_srvs::srv::Trigger>(
      "/reload_all_robot",
      std::bind(&SimZ01StdRobocup::HandleReloadAll, this, _1, _2));
  // /reset_*: only moves the base (position + heading + base velocity zeroed); joint angles/velocities/torques stay unchanged.
  reset_robot_srvs_.resize(RobotModelSpec::kRobotCount);
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    const std::string name = "/reset_robot_0" + std::to_string(i + 1);
    reset_robot_srvs_[i] = master_node_->create_service<std_srvs::srv::Trigger>(
        name, [this, i](const std_srvs::srv::Trigger::Request::SharedPtr& req,
                        std_srvs::srv::Trigger::Response::SharedPtr res) {
          HandleResetRobot(i, req, res);
        });
  }
  reset_all_srv_ = master_node_->create_service<std_srvs::srv::Trigger>(
      "/reset_all_robot", std::bind(&SimZ01StdRobocup::HandleResetAll, this, _1, _2));
  reset_ball_srv_ = master_node_->create_service<std_srvs::srv::Trigger>(
      "/reset_ball", std::bind(&SimZ01StdRobocup::HandleResetBall, this, _1, _2));

  // The goal position is static, so re-sending at 5Hz is enough (late subscribers can still get it).
  goal_pub_timer_ = master_node_->create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&SimZ01StdRobocup::PublishGoals, this));

  // ---- The 7 nodes share one executor thread ----
  executor_ = std::make_unique<SimRosExecutor>([this]() {
    if (sim_ != nullptr) {
      sim_->exitrequest.store(1);  // notify RenderLoop to exit, so launch doesn't have to SIGKILL
    }
  });
  executor_->AddNode(master_node_);
  for (auto& robot : robots_) {
    executor_->AddNode(robot->node());
  }
}

SimZ01StdRobocup::~SimZ01StdRobocup() {
  // Stop the spin thread first, so no callback is accessing members while they are destroyed afterwards.
  if (executor_) {
    executor_->Stop();
  }
}

void SimZ01StdRobocup::DeclareParameters() {
  // xml_path is pointed by the launch to the model under share/mj_sim/description/Z01_std_robocup/xml/.
  xml_path = master_node_->declare_parameter<std::string>("xml_path", "");
  master_node_->declare_parameter<std::string>("record_folder", "");
  const bool enable_control = master_node_->declare_parameter<bool>("enable_control", true);
  state_publish_period_us_ =
      master_node_->declare_parameter<std::int64_t>("state_publish_period_us", 5000);
  // Declared only, not read: the actual values are injected into the robot nodes by CreateRobotChannels via parameter_overrides.
  master_node_->declare_parameter<std::int64_t>("driver_status_period_ms", 200);
  base_z_ = master_node_->declare_parameter<double>("base_z", 1.0);
  const auto ball_spawn = master_node_->declare_parameter<std::vector<double>>(
      "ball_spawn", std::vector<double>{0.0, 0.0, 0.11});
  if (ball_spawn.size() != 3) {
    throw std::invalid_argument("ball_spawn 必须是 [x, y, z] 三个值");
  }
  std::copy(ball_spawn.begin(), ball_spawn.end(), ball_spawn_);
  camera_period_us_list_ = master_node_->declare_parameter<std::vector<int64_t>>(
      "camera_period_us_list",
      std::vector<int64_t>(RobotModelSpec::kRobotCount, static_cast<int64_t>(33333)));
  camera_resolution_ = master_node_->declare_parameter<std::vector<int64_t>>(
      "camera_resolution", std::vector<int64_t>{0, 0});
  if (camera_resolution_.size() != 2 || camera_resolution_[0] < 0 || camera_resolution_[1] < 0) {
    throw std::invalid_argument("camera_resolution must be [width, height] (>= 0; [0, 0] = MJCF value)");
  }
  depthcam_wait_us_ = master_node_->declare_parameter<std::int64_t>("depthcam_wait_us", 0);
  if (depthcam_wait_us_ > 0) {
    RCLCPP_WARN(master_node_->get_logger(),
                "depthcam_wait_us=%ld > 0: physics holds sim_->mtx while waiting, which "
                "starves depth-scene building; keep 0 unless synchronous capture is required",
                static_cast<long>(depthcam_wait_us_));
  }
  track_robot_index_ = master_node_->declare_parameter<int>("track_robot_index", 0);
  camera_distance_ = master_node_->declare_parameter<double>("camera_distance", 16.0);
  camera_azimuth_ = master_node_->declare_parameter<double>("camera_azimuth", 90.0);
  camera_elevation_ = master_node_->declare_parameter<double>("camera_elevation", -35.0);
  camera_lookat_z_ = master_node_->declare_parameter<double>("camera_lookat_z", 0.5);
  sideline_margin_ = master_node_->declare_parameter<double>("sideline_margin", 0.7);
  const auto team_a = master_node_->declare_parameter<std::vector<double>>(
      "team_a_x_range", std::vector<double>{0.5, 6.5});
  const auto team_b = master_node_->declare_parameter<std::vector<double>>(
      "team_b_x_range", std::vector<double>{-6.5, -0.5});
  min_teammate_distance_ =
      master_node_->declare_parameter<double>("min_teammate_distance", 1.0);
  spawn_max_attempts_ = master_node_->declare_parameter<int>("spawn_max_attempts", 50);
  initial_joint_positions_ = master_node_->declare_parameter<std::vector<double>>(
      "initial_joint_positions", std::vector<double>{});

  // Grouped window/physics-pace parameters: viewer.* only affects the UI display, dynamics.* only affects the physics stepping pace.
  // Parameter names and defaults are defined in sim_common/SimRuntimeOptions.hpp (shared with the single-robot SimNodeBase);
  // the actual write into sim_ is done by MujocoSimBase::ApplyStartupOptions() before RenderLoop().
  viewer_options_ = sim_common::DeclareViewerOptions(master_node_.get());
  dynamics_options_ = sim_common::DeclareDynamicsOptions(master_node_.get());
  // Error injection: sampling is done in each robot's RobotChannel::LoadModel() (only there are the joint table
  // and timestep known); here the parameters are only read and injected into the 6 robots.
  error_options_ = sim_common::DeclareErrorOptions(master_node_.get());

  const auto read_range = [](const std::vector<double>& values, const char* name) {
    if (values.size() != 2) {
      throw std::invalid_argument(std::string(name) + " 必须是 [min, max] 两个值");
    }
    return std::array<double, 2>{values[0], values[1]};
  };
  const auto range_a = read_range(team_a, "team_a_x_range");
  const auto range_b = read_range(team_b, "team_b_x_range");
  std::copy(range_a.begin(), range_a.end(), team_a_x_range_);
  std::copy(range_b.begin(), range_b.end(), team_b_x_range_);
  if (camera_period_us_list_.size() != static_cast<std::size_t>(RobotModelSpec::kRobotCount)) {
    throw std::invalid_argument("camera_period_us_list 必须给 6 个值（robot_01..robot_06）");
  }
  if (!initial_joint_positions_.empty() &&
      initial_joint_positions_.size() != static_cast<std::size_t>(RobotModelSpec::kJointCount)) {
    throw std::invalid_argument("initial_joint_positions 要么留空（全 0），要么给 29 个值");
  }
  // robocup_sim multi-robot patch: 6-bit active mask, separated by commas or spaces.
  const std::string mask_str =
      master_node_->declare_parameter<std::string>("robot_active_mask", "1,1,1,1,1,1");
  std::string normalized = mask_str;
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::istringstream mask_stream(normalized);
  std::array<int, RobotModelSpec::kRobotCount> mask_values{};
  int mask_count = 0;
  int mask_value = 0;
  while (mask_stream >> mask_value) {
    if (mask_count >= RobotModelSpec::kRobotCount) {
      throw std::invalid_argument("robot_active_mask 只能给 6 个值（robot_01..robot_06）");
    }
    mask_values[mask_count++] = mask_value;
  }
  if (mask_count != RobotModelSpec::kRobotCount) {
    throw std::invalid_argument("robot_active_mask 必须给 6 个 0/1 值（robot_01..robot_06）");
  }
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    if (mask_values[i] != 0 && mask_values[i] != 1) {
      throw std::invalid_argument("robot_active_mask 每位只能是 0 或 1");
    }
    active_mask_[i] = (mask_values[i] != 0);
  }

  RCLCPP_INFO(master_node_->get_logger(), "xml_path = %s", xml_path.c_str());
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    RCLCPP_INFO(master_node_->get_logger(),
                "  robot_0%d: /robot_0%d active=%d camera_period_us=%ld", i + 1, i + 1,
                active_mask_[i] ? 1 : 0,
                static_cast<long>(active_mask_[i] ? camera_period_us_list_[i] : 0));
  }
  RCLCPP_INFO(master_node_->get_logger(), "enable_control=%d track_robot_index=%d", enable_control,
              track_robot_index_);
}

void SimZ01StdRobocup::CreateRobotChannels() {
  const bool enable_control = master_node_->get_parameter("enable_control").as_bool();
  const std::int64_t driver_status_period_ms =
      master_node_->get_parameter("driver_status_period_ms").as_int();
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    const RobotModelSpec spec = MakeRobotModelSpec(i);

    RobotChannelOptions opts;
    opts.active = active_mask_[i];
    opts.ros.active = active_mask_[i];
    opts.ros.node_name = spec.RosNodeName();
    opts.ros.topic_prefix = spec.ros_prefix;
    opts.ros.control_joint_names = ControlJointNames();
    opts.ros.joint_states_layout = PublishedJointStatesLayout();
    opts.ros.driver_status_message =
        "mujoco simulation online (robocup " + spec.mj_prefix.substr(0, spec.mj_prefix.size() - 1) +
        ")";
    opts.ros.camera_frame_id = spec.mj_prefix + "depth_cam_optical_frame";
    opts.mj_config.joint_names = spec.mj_joint_names;
    opts.mj_config.actuator_names = spec.mj_actuator_names;
    opts.mj_config.base_name = spec.mj_base_name;
    opts.mj_config.orientation_sensor_name = spec.mj_orientation_sensor;
    opts.mj_config.gyro_sensor_name = spec.mj_gyro_sensor;
    opts.mj_config.acc_sensor_name = spec.mj_acc_sensor;
    opts.mj_config.camera_names = {spec.mj_camera_name};
    opts.initial_joint_positions = initial_joint_positions_;
    opts.state_publish_period_us = state_publish_period_us_;
    opts.camera_period_us = active_mask_[i] ? camera_period_us_list_[i] : 0;
    opts.depthcam_wait_us = depthcam_wait_us_;
    opts.errors = error_options_;

    // Robot node parameters are injected via parameter_overrides: they are not in the YAML's
    // sim_z01_std_robocup section, avoiding "mistyped section name -> parameters silently revert to defaults".
    rclcpp::NodeOptions node_options;
    // Disable global parameters/remaps: __node:=sim_z01_std_robocup on the launch command line would apply to
    // all nodes in the process; without disabling it the 6 robot nodes would all be renamed to the same name (topic prefixes are still
    // decided by topic_prefix, so functionality is unaffected, but node names would clash and logs and node list would be confusing).
    node_options.use_global_arguments(false);
    node_options.parameter_overrides({
        {"enable_control", enable_control},
        {"driver_status_period_ms", driver_status_period_ms},
        {"camera_period_us", opts.camera_period_us},
    });
    robots_[i] = std::make_unique<RobotChannel>(spec, opts, node_options);
  }
}

void SimZ01StdRobocup::Start() {
  if (executor_) {
    executor_->Start();
  }
}

// ---------------------------------------------------------------- MuJoCo lifecycle

void SimZ01StdRobocup::InitRobotState(mjData* d) {
  if (m_ == nullptr || d == nullptr) {
    return;
  }
  // Name mapping + scene lookups only need m_, and are done before writing qpos.
  if (!LookupSceneObjects()) {
    return;
  }
  bool ok = true;
  for (auto& robot : robots_) {
    ok = robot->LoadModel(m_) && ok;
  }
  if (!ok) {
    RCLCPP_ERROR(master_node_->get_logger(),
                 "机器人名字映射失败：机器人将不受控（检查 robot_0X_ 前缀与模型是否一致）");
    return;
  }

  // The 6 robots are placed randomly by the spawn rules: outside the two sidelines, teammates at least min_teammate_distance apart.
  std::vector<Eigen::Vector2d> team_poses[2];
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    const int team = robots_[i]->team() - 1;
    const SpawnPose pose = SampleSpawn(i, team_poses[team]);
    robots_[i]->ApplyPose(d, pose);
    team_poses[team].emplace_back(pose.x, pose.y);
    RCLCPP_INFO(master_node_->get_logger(), "robot_0%d spawn: x=%.2f y=%.2f yaw=%.2f", i + 1,
                pose.x, pose.y, pose.yaw);
  }
  // Put the ball at the center spot (the model default is also the center spot; ensure it once more here).
  ApplyBallPose(d, ball_spawn_);
  ApplyBallTwist(d, nullptr);
}

void SimZ01StdRobocup::InitInterface() {
  // InitRobotState has already done the name mapping and lookups; here we only mark the interface as available.
  interface_ready_ = ball_body_id_ >= 0;
  if (!interface_ready_) {
    RCLCPP_ERROR(master_node_->get_logger(), "接口初始化失败：球/球门查表不完整");
  }
}

void SimZ01StdRobocup::InitCamera() {
  if (sim_ == nullptr || m_ == nullptr) {
    return;
  }
  if (IsHeadlessMode()) {
    RCLCPP_WARN(master_node_->get_logger(),
                "headless mode: no render loop; /robot_0X camera image topics will not publish");
  }
  if (camera_resolution_[0] > 0 && camera_resolution_[1] > 0) {
    // Override the MJCF camera resolution before the cameras are configured, so the
    // render slots, the published images and camera_info all use the new size.
    // fovy is unchanged, so the field of view stays the same.
    for (auto& robot : robots_) {
      const int cam_id = mj_name2id(m_, mjOBJ_CAMERA, robot->spec().mj_camera_name.c_str());
      if (cam_id >= 0) {
        m_->cam_resolution[cam_id * 2] = static_cast<int>(camera_resolution_[0]);
        m_->cam_resolution[cam_id * 2 + 1] = static_cast<int>(camera_resolution_[1]);
      }
    }
    RCLCPP_INFO(master_node_->get_logger(), "robot camera resolution override: %ldx%ld",
                static_cast<long>(camera_resolution_[0]), static_cast<long>(camera_resolution_[1]));
  }
  for (auto& robot : robots_) {
    if (!robot->ConfigureCamera(m_, sim_.get())) {
      RCLCPP_ERROR(master_node_->get_logger(), "robot_0%d 深度相机配置失败", robot->index() + 1);
    }
  }
  {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    sim_->SetDepthCameraCount(RobotModelSpec::kRobotCount);
    sim_->SetDepthPreviewSlot(-1);  // a tiled preview of 6 streams is pointless; turn off the permanent preview
    if (track_robot_index_ >= 1 && track_robot_index_ <= RobotModelSpec::kRobotCount) {
      // Track the specified robot (the view can still be changed manually in the window UI).
      sim_->cam.type = mjCAMERA_TRACKING;
      sim_->cam.fixedcamid = -1;
      sim_->cam.trackbodyid = robots_[track_robot_index_ - 1]->base_body_id();
      sim_->cam.distance = kTrackCameraDistance;
      sim_->cam.azimuth = kTrackCameraAzimuth;
      sim_->cam.elevation = kTrackCameraElevation;
      sim_->camera = 1;
      RCLCPP_INFO(master_node_->get_logger(), "窗口相机跟踪 robot_0%d", track_robot_index_);
    } else {
      // Default free overview of the whole field: camera fixed above the center spot, looking at the field center.
      sim_->cam.type = mjCAMERA_FREE;
      sim_->cam.fixedcamid = -1;
      sim_->cam.trackbodyid = 0;
      sim_->cam.lookat[0] = 0.0;
      sim_->cam.lookat[1] = 0.0;
      sim_->cam.lookat[2] = camera_lookat_z_;
      sim_->cam.distance = camera_distance_;
      sim_->cam.azimuth = camera_azimuth_;
      sim_->cam.elevation = camera_elevation_;
      sim_->camera = 0;
      RCLCPP_INFO(master_node_->get_logger(),
                  "窗口相机自由俯瞰全场（distance=%.1f azimuth=%.1f elevation=%.1f）",
                  camera_distance_, camera_azimuth_, camera_elevation_);
    }
  }
}

void SimZ01StdRobocup::ComputeControl(const mjModel* m, mjData* d) {
  if (!interface_ready_ || d == nullptr) {
    return;
  }
  for (auto& robot : robots_) {
    robot->ComputeControl(m, d);
  }
}

void SimZ01StdRobocup::PostComputeControl(const mjModel* m, mjData* d) {
  (void)m;
  if (d == nullptr) {
    return;
  }
  // Each robot only rewrites its own 29 actuators, without interfering with each other.
  for (auto& robot : robots_) {
    robot->ApplyTorqueDelay(d);
  }
}

void SimZ01StdRobocup::ExchangeMessages(double sync_sim) {
  if (!interface_ready_ || d_ == nullptr) {
    return;
  }
  // Reset/ball operations run on the physics thread (ROS callbacks only set bits): modify the state before stepping.
  ApplyPendingRequests(d_);

  const std::int64_t time_us = static_cast<std::int64_t>(d_->time * 1.0e6);
  const bool time_reset = (d_->time - sync_sim) <= 1.0e-4;

  // robocup_sim multi-robot patch: robots not on the field are frozen off the field every physics step.
  for (auto& robot : robots_) {
    if (!robot->active()) {
      robot->Park(d_);
    }
  }

  PublishTick(d_, time_us, time_reset);
  for (auto& robot : robots_) {
    if (!robot->active()) {
      continue;
    }
    robot->PublishTick(d_, time_us, time_reset);
    robot->CameraTick(time_us, time_reset);
  }
  CheckCapacity(d_);
}

void SimZ01StdRobocup::Cleanup() { interface_ready_ = false; }

// ---------------------------------------------------------------- Scene lookups

bool SimZ01StdRobocup::LookupSceneObjects() {
  ball_body_id_ = mj_name2id(m_, mjOBJ_BODY, "soccer_ball");
  if (ball_body_id_ < 0) {
    RCLCPP_ERROR(master_node_->get_logger(), "模型里找不到 soccer_ball");
    return false;
  }
  const int ball_joint = m_->body_jntadr[ball_body_id_];
  ball_qpos_adr_ = m_->jnt_qposadr[ball_joint];
  ball_dof_adr_ = m_->jnt_dofadr[ball_joint];

  const int preview_body = mj_name2id(m_, mjOBJ_BODY, "ball_preview");
  ball_preview_mocap_id_ = preview_body >= 0 ? m_->body_mocapid[preview_body] : -1;

  // Goal positions are read from the model (not hard-coded): team A defends the +x goal and attacks the -x goal; team B the opposite.
  const auto goal_x = [this](const char* name, double fallback) {
    const int id = mj_name2id(m_, mjOBJ_BODY, name);
    if (id < 0) {
      RCLCPP_WARN(master_node_->get_logger(), "球门 body %s 不存在，用兜底值 %.2f", name, fallback);
      return fallback;
    }
    return m_->body_pos[3 * id];
  };
  goal_world_pos_[0][0] = goal_x("goal_self_post_l", kGoalSelfX);   // team A's attacking goal
  goal_world_pos_[1][0] = goal_x("goal_oppo_group", kGoalOppositeX);  // team B's attacking goal
  for (auto& goal : goal_world_pos_) {
    goal[1] = 0.0;
    goal[2] = kGoalPublishZ;
  }
  RCLCPP_INFO(master_node_->get_logger(),
              "场景就绪: ball qpos=%d dof=%d, goal_team_a x=%.2f, goal_team_b x=%.2f",
              ball_qpos_adr_, ball_dof_adr_, goal_world_pos_[0][0], goal_world_pos_[1][0]);
  return true;
}

// ---------------------------------------------------------------- Reset

SpawnPose SimZ01StdRobocup::SampleSpawn(
    int index, const std::vector<Eigen::Vector2d>& teammates) {
  const bool team_a = robots_[index]->team() == 1;
  const double y = (team_a ? 1.0 : -1.0) * (kSidelineY + sideline_margin_);
  const double* range = team_a ? team_a_x_range_ : team_b_x_range_;
  std::uniform_real_distribution<double> dist(range[0], range[1]);

  SpawnPose pose;
  pose.y = y;
  pose.z = base_z_;
  // Facing into the field: outside the +y sideline faces -y (yaw=-90°), outside the -y sideline faces +y (yaw=+90°).
  pose.yaw = team_a ? -M_PI_2 : M_PI_2;

  for (int attempt = 0; attempt < spawn_max_attempts_; ++attempt) {
    pose.x = dist(rng_);
    const bool too_close = std::any_of(
        teammates.begin(), teammates.end(), [&](const Eigen::Vector2d& other) {
          return std::hypot(pose.x - other.x(), y - other.y()) < min_teammate_distance_;
        });
    if (!too_close) {
      return pose;
    }
  }
  RCLCPP_WARN(master_node_->get_logger(),
              "robot_0%d 出生点重采样 %d 次仍不满足 %.2fm 间距，放宽约束", index + 1,
              spawn_max_attempts_, min_teammate_distance_);
  return pose;
}

void SimZ01StdRobocup::ApplyPendingRequests(mjData* d) {
  if (d == nullptr) {
    return;
  }
  bool changed = false;

  const std::uint32_t reload_mask = reload_robot_mask_.exchange(0, std::memory_order_acq_rel);
  const std::uint32_t reset_mask = reset_robot_mask_.exchange(0, std::memory_order_acq_rel);
  // Both request types must "place at the sideline", so spawn points are sampled once over the union, then each is placed by its own semantics.
  const std::uint32_t mask = reload_mask | reset_mask;
  if (mask != 0) {
    // Within a team, sample in index order: later-sampled robots avoid "teammate positions already placed this round",
    // and teammates not being reset use their current positions as constraints.
    std::vector<Eigen::Vector2d> team_poses[2];
    for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
      if ((mask & (1u << i)) == 0) {
        team_poses[robots_[i]->team() - 1].push_back(robots_[i]->BaseXy(d));
      }
    }
    for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
      if ((mask & (1u << i)) == 0) {
        continue;
      }
      const int team = robots_[i]->team() - 1;
      const SpawnPose pose = SampleSpawn(i, team_poses[team]);
      const bool full_reload = (reload_mask & (1u << i)) != 0;
      if (full_reload) {
        // /reload_*: base pose + joint angles back to initial + velocities zeroed + command cache cleared (torques zeroed).
        robots_[i]->ReloadToInitial(d, pose);
        RCLCPP_INFO(master_node_->get_logger(),
                    "robot_0%d reload: x=%.2f y=%.2f（关节回到初始位姿、速度清零、力矩清空）", i + 1,
                    pose.x, pose.y);
      } else {
        // /reset_*: only moves the base (position + heading + base velocity zeroed); joint state stays as is.
        if (!robots_[i]->ResetBase(d, pose)) {
          continue;
        }
        RCLCPP_INFO(master_node_->get_logger(),
                    "robot_0%d reset: x=%.2f y=%.2f（关节角/速度/力矩保持不变）", i + 1, pose.x,
                    pose.y);
      }
      team_poses[team].emplace_back(pose.x, pose.y);
      changed = true;
    }
  }

  if (reset_ball_pending_.exchange(false, std::memory_order_acq_rel)) {
    ApplyBallPose(d, ball_spawn_);
    ApplyBallTwist(d, nullptr);
    changed = true;
    RCLCPP_INFO(master_node_->get_logger(), "ball reset: (%.2f, %.2f, %.2f)", ball_spawn_[0],
                ball_spawn_[1], ball_spawn_[2]);
  }
  const std::uint32_t pose_mask = robot_pose_mask_.exchange(0, std::memory_order_acq_rel);
  for (int i = 0; i < RobotModelSpec::kRobotCount; ++i) {
    if ((pose_mask & (1u << i)) == 0) {
      continue;
    }
    SpawnPose pose;
    pose.x = robot_pose_req_[i][0].load();
    pose.y = robot_pose_req_[i][1].load();
    pose.z = base_z_;
    pose.yaw = robot_pose_req_[i][2].load();
    if (robots_[i]->ResetBase(d, pose)) {
      RCLCPP_INFO(master_node_->get_logger(), "robot_0%d placed: x=%.2f y=%.2f yaw=%.2f", i + 1, pose.x,
                  pose.y, pose.yaw);
      changed = true;
    }
  }
  if (ball_pose_pending_.exchange(false, std::memory_order_acq_rel)) {
    const double xyz[3] = {ball_pose_req_[0].load(), ball_pose_req_[1].load(),
                           ball_pose_req_[2].load()};
    ApplyBallPose(d, xyz);
    changed = true;
  }
  if (ball_twist_pending_.exchange(false, std::memory_order_acq_rel)) {
    const double vxyz[3] = {ball_twist_req_[0].load(), ball_twist_req_[1].load(),
                            ball_twist_req_[2].load()};
    ApplyBallTwist(d, vxyz);
    changed = true;
  }
  if (ball_preview_pending_.exchange(false, std::memory_order_acq_rel)) {
    if (ball_preview_mocap_id_ >= 0) {
      const double x = ball_preview_req_[0].load();
      const double y = ball_preview_req_[1].load();
      const double z = ball_preview_req_[2].load();
      d->mocap_pos[3 * ball_preview_mocap_id_ + 0] = x;
      d->mocap_pos[3 * ball_preview_mocap_id_ + 1] = y;
      // z < 0 means the preview point is hidden (placed below the ground, consistent with football_player's convention).
      d->mocap_pos[3 * ball_preview_mocap_id_ + 2] =
          z < 0.0 ? -std::abs(z) - 10.0 : z;
      changed = true;
    }
  }

  if (changed) {
    // After changing position/velocity, run a forward computation once so derived quantities such as contacts and sensors are immediately consistent.
    mj_forward(m_, d);
  }
}

void SimZ01StdRobocup::ApplyBallPose(mjData* d, const double* xyz) {
  if (ball_qpos_adr_ < 0 || d == nullptr || xyz == nullptr) {
    return;
  }
  // Ball radius 0.11: when the requested height is below the radius, place it at the radius to avoid burying the ball in the ground.
  const double z = std::max(xyz[2], 0.11);
  d->qpos[ball_qpos_adr_ + 0] = xyz[0];
  d->qpos[ball_qpos_adr_ + 1] = xyz[1];
  d->qpos[ball_qpos_adr_ + 2] = z;
  d->qpos[ball_qpos_adr_ + 3] = 1.0;
  d->qpos[ball_qpos_adr_ + 4] = 0.0;
  d->qpos[ball_qpos_adr_ + 5] = 0.0;
  d->qpos[ball_qpos_adr_ + 6] = 0.0;
}

void SimZ01StdRobocup::ApplyBallTwist(mjData* d, const double* vxyz) {
  if (ball_dof_adr_ < 0 || d == nullptr) {
    return;
  }
  // A free joint has 6 DOF: vxyz only gives the world-frame linear velocity (3); angular velocity is always zeroed.
  for (int i = 0; i < 6; ++i) {
    d->qvel[ball_dof_adr_ + i] = (vxyz != nullptr && i < 3) ? vxyz[i] : 0.0;
  }
}

// ---------------------------------------------------------------- Publishing

void SimZ01StdRobocup::PublishTick(const mjData* d, std::int64_t time_us, bool time_reset) {
  if (ball_body_id_ < 0) {
    return;
  }
  // Same tick alignment strategy as the robot channels: realign when time is reset/falls too far behind.
  if (time_reset || time_us + state_publish_period_us_ < next_ball_pub_time_us_) {
    next_ball_pub_time_us_ = time_us;
  }
  if (time_us < next_ball_pub_time_us_) {
    return;
  }
  next_ball_pub_time_us_ += state_publish_period_us_;

  // Ball position/velocity (world frame): objective quantities shared by the 6 robots; the robot side converts them to its base frame itself.
  geometry_msgs::msg::Point pose;
  pose.x = d->qpos[ball_qpos_adr_ + 0];
  pose.y = d->qpos[ball_qpos_adr_ + 1];
  pose.z = d->qpos[ball_qpos_adr_ + 2];
  ball_pose_pub_->publish(pose);

  geometry_msgs::msg::Vector3 twist;
  twist.x = d->qvel[ball_dof_adr_ + 0];
  twist.y = d->qvel[ball_dof_adr_ + 1];
  twist.z = d->qvel[ball_dof_adr_ + 2];
  ball_twist_pub_->publish(twist);
}

void SimZ01StdRobocup::PublishGoals() {
  geometry_msgs::msg::Point team_a;
  team_a.x = goal_world_pos_[0][0];
  team_a.y = goal_world_pos_[0][1];
  team_a.z = goal_world_pos_[0][2];
  goal_team_a_pub_->publish(team_a);

  geometry_msgs::msg::Point team_b;
  team_b.x = goal_world_pos_[1][0];
  team_b.y = goal_world_pos_[1][1];
  team_b.z = goal_world_pos_[1][2];
  goal_team_b_pub_->publish(team_b);
}

void SimZ01StdRobocup::CheckCapacity(const mjData* d) {
  const std::int64_t time_us = static_cast<std::int64_t>(d->time * 1.0e6);
  if (time_us < next_capacity_check_us_) {
    return;
  }
  next_capacity_check_us_ = time_us + kCapacityCheckIntervalUs;
  const int contact_full = d->warning[mjWARN_CONTACTFULL].number;
  const int constraint_full = d->warning[mjWARN_CNSTRFULL].number;
  if (contact_full != 0 || constraint_full != 0) {
    RCLCPP_WARN(master_node_->get_logger(),
                "模型容量不足：CONTACTFULL=%d CNSTRFULL=%d (ncon=%d nefc=%d) "
                "请提高 XML 的 nconmax/njmax",
                contact_full, constraint_full, d->ncon, d->nefc);
  }
}

// ---------------------------------------------------------------- Service and subscription callbacks

std::string SimZ01StdRobocup::StatusMessage(bool reload, uint32_t robot_mask,
                                            bool ball_reset) const {
  std::string message = DescribeRequest(robot_mask, ball_reset);
  if (robot_mask != 0) {
    message += reload ? "（完整重载：基座位姿 + 关节角回到初始 + 速度清零 + 力矩清空）"
                      : "（只挪基座：位置 + 朝向 + 基座速度清零，关节角/速度/力矩保持不变）";
  }
  message += "; 将在下一个物理步生效";
  if (sim_ != nullptr) {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    if (sim_->run == 0) {
      message += "（注意：MuJoCo 窗口当前是暂停状态，恢复运行后才会执行）";
    }
  }
  return message;
}

void SimZ01StdRobocup::HandleReloadRobot(int index,
                                         const std_srvs::srv::Trigger::Request::SharedPtr& req,
                                         std_srvs::srv::Trigger::Response::SharedPtr res) {
  (void)req;
  const uint32_t mask = 1u << index;
  reload_robot_mask_.fetch_or(mask, std::memory_order_acq_rel);
  res->success = true;
  res->message = StatusMessage(true, mask, false);
}

void SimZ01StdRobocup::HandleReloadAll(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                                       std_srvs::srv::Trigger::Response::SharedPtr res) {
  (void)req;
  // Set all 6 bits at once: the 6 robots reload together in the same physics step, rather than as 6 independent requests.
  const uint32_t mask = (1u << RobotModelSpec::kRobotCount) - 1u;
  reload_robot_mask_.fetch_or(mask, std::memory_order_acq_rel);
  res->success = true;
  res->message = StatusMessage(true, mask, false);
}

void SimZ01StdRobocup::HandleResetRobot(int index,
                                        const std_srvs::srv::Trigger::Request::SharedPtr& req,
                                        std_srvs::srv::Trigger::Response::SharedPtr res) {
  (void)req;
  const uint32_t mask = 1u << index;
  reset_robot_mask_.fetch_or(mask, std::memory_order_acq_rel);
  res->success = true;
  res->message = StatusMessage(false, mask, false);
}

void SimZ01StdRobocup::HandleResetAll(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                                      std_srvs::srv::Trigger::Response::SharedPtr res) {
  (void)req;
  const uint32_t mask = (1u << RobotModelSpec::kRobotCount) - 1u;
  reset_robot_mask_.fetch_or(mask, std::memory_order_acq_rel);
  res->success = true;
  res->message = StatusMessage(false, mask, false);
}

void SimZ01StdRobocup::HandleResetBall(const std_srvs::srv::Trigger::Request::SharedPtr& req,
                                       std_srvs::srv::Trigger::Response::SharedPtr res) {
  (void)req;
  reset_ball_pending_.store(true, std::memory_order_release);
  res->success = true;
  res->message = StatusMessage(false, 0, true);
}

void SimZ01StdRobocup::HandleSetBallPose(const geometry_msgs::msg::Point::SharedPtr msg) {
  ball_pose_req_[0].store(msg->x, std::memory_order_relaxed);
  ball_pose_req_[1].store(msg->y, std::memory_order_relaxed);
  ball_pose_req_[2].store(msg->z, std::memory_order_relaxed);
  ball_pose_pending_.store(true, std::memory_order_release);
}

void SimZ01StdRobocup::HandleSetBallTwist(const geometry_msgs::msg::Vector3::SharedPtr msg) {
  ball_twist_req_[0].store(msg->x, std::memory_order_relaxed);
  ball_twist_req_[1].store(msg->y, std::memory_order_relaxed);
  ball_twist_req_[2].store(msg->z, std::memory_order_relaxed);
  ball_twist_pending_.store(true, std::memory_order_release);
}

void SimZ01StdRobocup::HandleBallPreview(const geometry_msgs::msg::Point::SharedPtr msg) {
  ball_preview_req_[0].store(msg->x, std::memory_order_relaxed);
  ball_preview_req_[1].store(msg->y, std::memory_order_relaxed);
  ball_preview_req_[2].store(msg->z, std::memory_order_relaxed);
  ball_preview_pending_.store(true, std::memory_order_release);
}

}  // namespace sim_z01_std_robocup

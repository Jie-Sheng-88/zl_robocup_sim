#include "sim_z01_std_robocup/SimRosExecutor.h"

#include <chrono>
#include <utility>

#include <pthread.h>

namespace sim_z01_std_robocup {

SimRosExecutor::SimRosExecutor(std::function<void()> on_shutdown)
    : on_shutdown_(std::move(on_shutdown)) {}

SimRosExecutor::~SimRosExecutor() { Stop(); }

void SimRosExecutor::AddNode(const rclcpp::Node::SharedPtr& node) {
  if (running_) {
    return;  // no new nodes accepted after Start
  }
  nodes_.push_back(node);
}

void SimRosExecutor::Start() {
  if (running_) {
    return;
  }
  running_ = true;
  spin_thread_ = std::thread(&SimRosExecutor::SpinLoop, this);
  pthread_setname_np(spin_thread_.native_handle(), "sim_ros_exec");
}

void SimRosExecutor::Stop() {
  running_ = false;
  executor_.cancel();
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
}

void SimRosExecutor::SpinLoop() {
  for (const auto& node : nodes_) {
    executor_.add_node(node);
  }
  while (running_ && rclcpp::ok()) {
    // spin_some returns after handling all ready callbacks; waits at most 500µs when there is no work.
    executor_.spin_some(std::chrono::microseconds(500));
  }
  // After ROS 2 receives SIGINT/SIGTERM, notify the MuJoCo GUI/physics loop to exit synchronously,
  // otherwise RenderLoop keeps blocking and launch can only SIGKILL the sim process in the end.
  if (on_shutdown_) {
    on_shutdown_();
  }
  for (const auto& node : nodes_) {
    executor_.remove_node(node);
  }
}

}  // namespace sim_z01_std_robocup

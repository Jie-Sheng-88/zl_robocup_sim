#ifndef SIMZ01STDROBOCUP_SIMROSEXECUTOR_H
#define SIMZ01STDROBOCUP_SIMROSEXECUTOR_H

#include <atomic>
#include <functional>
#include <thread>
#include <vector>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

namespace sim_z01_std_robocup {

// The multi-robot simulation has 7 rclcpp::Nodes (1 main node + 6 robots), sharing one
// SingleThreadedExecutor and one spin thread.
//
// Difference from the single-robot simulation (SimNodeBase::RunRosExecutor uses spin_once(1ms)):
// 6 robots × 200Hz commands ≈ 1200 msg/s; spin_once handling only one callback per millisecond would back up,
// so spin_some() is used here to handle all "currently ready callbacks" at once (waiting at most 500µs when there is no work).
class SimRosExecutor {
 public:
  explicit SimRosExecutor(std::function<void()> on_shutdown = {});
  ~SimRosExecutor();

  // Must be called before Start().
  void AddNode(const rclcpp::Node::SharedPtr& node);
  // Start the spin thread.
  void Start();
  // Stop the spin thread and run on_shutdown before exiting (used to set sim_->exitrequest).
  void Stop();

 private:
  void SpinLoop();

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<rclcpp::Node::SharedPtr> nodes_;
  std::function<void()> on_shutdown_;
  std::thread spin_thread_;
  std::atomic<bool> running_{false};
};

}  // namespace sim_z01_std_robocup

#endif  // SIMZ01STDROBOCUP_SIMROSEXECUTOR_H

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "sim_z01_std_robocup/SimZ01StdRobocup.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // Run() starts the MuJoCo render loop and the physics thread; the node starts a separate ROS executor thread internally
  // (1 main node + 6 robot nodes share one executor).
  auto node = std::make_shared<sim_z01_std_robocup::SimZ01StdRobocup>();
  // Start() must be called once the shared_ptr is ready, to avoid shared_from_this failing during construction.
  node->Start();
  node->Run();
  return 0;
}

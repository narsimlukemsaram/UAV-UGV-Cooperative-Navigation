#include "roaf3d/node/roaf3d_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr odom_node(new roaf3d_node);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(odom_node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
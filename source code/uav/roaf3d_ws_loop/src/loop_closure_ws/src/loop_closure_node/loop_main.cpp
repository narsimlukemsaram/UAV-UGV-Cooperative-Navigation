#include "loop_closure_node.h"

int main(int argc, char **argv) {

  rclcpp::init(argc, argv);

  auto loop_node = std::make_shared<loop_closure::loopClosureNode>();

  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(loop_node);

  rclcpp::WallRate rate(100);

  while(rclcpp::ok()){

    executor.spin_some();

    loop_node->run();

    rate.sleep();
  }
  
  rclcpp::shutdown();
  
  return 0;
}
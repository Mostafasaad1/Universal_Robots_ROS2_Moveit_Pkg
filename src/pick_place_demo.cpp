#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <thread>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  
  auto node = std::make_shared<rclcpp::Node>("pick_place_demo", node_options);
  
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  RCLCPP_INFO(node->get_logger(), "Pick and Place Demo Node Initialized and Spinning.");

  // Clean shutdown
  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return 0;
}

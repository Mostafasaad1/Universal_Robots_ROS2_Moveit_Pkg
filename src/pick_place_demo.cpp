#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pick_place_demo");
  RCLCPP_INFO(node->get_logger(), "Initializing Pick and Place Demo Node...");
  rclcpp::shutdown();
  return 0;
}

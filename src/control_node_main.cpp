#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "precision_landing/control_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<precision_landing::ControlNode>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

#include "px4nmpc/nmpc_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<px4nmpc::NmpcNode>());
  rclcpp::shutdown();
  return 0;
}

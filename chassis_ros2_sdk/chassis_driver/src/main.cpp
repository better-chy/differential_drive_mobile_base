#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "chassis_driver/chassis_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<chassis_driver::ChassisNode> node;
  try {
    node = std::make_shared<chassis_driver::ChassisNode>();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("chassis_driver"), "startup failed: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

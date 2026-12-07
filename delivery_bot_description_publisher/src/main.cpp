// description_publisher: URDF -> /robot_description, /tf_static, and /joint_states -> /tf (delivery_bot_core#5).

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "delivery_bot_description_publisher/description_publisher_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_description_publisher::DescriptionPublisherNode>());
  rclcpp::shutdown();
  return 0;
}

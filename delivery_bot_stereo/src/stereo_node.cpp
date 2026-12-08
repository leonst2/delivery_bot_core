#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "delivery_bot_stereo/stereo_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_stereo::StereoNode>());
  rclcpp::shutdown();
  return 0;
}

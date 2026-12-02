// side_vision: moving objects in the side cameras -> /perception/side_points (delivery_bot_core#33).

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "delivery_bot_side_vision/side_vision_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_side_vision::SideVisionNode>());
  rclcpp::shutdown();
  return 0;
}

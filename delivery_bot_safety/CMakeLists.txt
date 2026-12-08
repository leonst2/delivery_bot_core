cmake_minimum_required(VERSION 3.8)
project(delivery_bot_safety)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# ROS-free command gating, unit tested without a node.
add_library(command_gate STATIC src/command_gate.cpp)
target_include_directories(command_gate PUBLIC include)
target_compile_features(command_gate PUBLIC cxx_std_17)

add_executable(safety src/safety_node.cpp)
target_compile_features(safety PRIVATE cxx_std_17)
target_link_libraries(safety command_gate rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS} ${std_msgs_TARGETS})

install(TARGETS safety DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_gate test/test_command_gate.cpp)
  target_link_libraries(test_command_gate command_gate)
endif()

ament_package()

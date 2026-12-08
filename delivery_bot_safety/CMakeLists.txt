cmake_minimum_required(VERSION 3.8)
project(delivery_bot_safety)

# Optimised by default: colcon passes no build type, and the scan check has a latency budget (< 20 ms).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(delivery_bot_collision REQUIRED)
find_package(delivery_bot_geometry REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)

# ROS-free decisions (command gating, zones, state machine), unit tested without a node.
add_library(safety_core STATIC src/command_gate.cpp src/zones.cpp src/safety_state.cpp)
target_include_directories(safety_core PUBLIC include)
target_compile_features(safety_core PUBLIC cxx_std_17)
target_link_libraries(safety_core PUBLIC Eigen3::Eigen delivery_bot_collision::delivery_bot_collision
  delivery_bot_geometry::delivery_bot_geometry)

add_executable(safety src/safety_node.cpp)
target_compile_features(safety PRIVATE cxx_std_17)
target_link_libraries(safety safety_core rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS} ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${tf2_msgs_TARGETS})

install(TARGETS safety DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_core
    test/test_command_gate.cpp
    test/test_zones.cpp
    test/test_safety_state.cpp
  )
  target_link_libraries(test_safety_core safety_core)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_node test/test_node.py
    ENV SAFETY_EXECUTABLE=$<TARGET_FILE:safety> TIMEOUT 60)
endif()

ament_package()

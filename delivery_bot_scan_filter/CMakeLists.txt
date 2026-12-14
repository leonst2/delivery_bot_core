cmake_minimum_required(VERSION 3.8)
project(delivery_bot_scan_filter)

# Optimised by default: colcon passes no build type, and the filter has a time budget (< 1 ms per 360-beam scan).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# Plain C++ library without ROS dependencies: the node and the tests use the same code.
add_library(${PROJECT_NAME} STATIC src/scan_filter.cpp src/tilt_estimator.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC include)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

# No fused multiply-add contraction (GCC contracts by default on ARM64, not on x86_64): the same scan must give the
# same output on the robot, in the sim and in CI.
set(DELIVERY_BOT_SCAN_FILTER_FP_FLAGS "")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(DELIVERY_BOT_SCAN_FILTER_FP_FLAGS -ffp-contract=off)
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic ${DELIVERY_BOT_SCAN_FILTER_FP_FLAGS})
endif()

add_executable(scan_filter src/scan_filter_node.cpp)
target_link_libraries(scan_filter ${PROJECT_NAME} rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS}
  ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${tf2_msgs_TARGETS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(scan_filter PRIVATE -Wall -Wextra -Wpedantic ${DELIVERY_BOT_SCAN_FILTER_FP_FLAGS})
endif()

install(TARGETS scan_filter DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/synthetic_scan.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_${PROJECT_NAME} test/test_scan_filter.cpp test/test_tilt_estimator.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
  target_compile_options(test_${PROJECT_NAME} PRIVATE ${DELIVERY_BOT_SCAN_FILTER_FP_FLAGS})
endif()

ament_package()

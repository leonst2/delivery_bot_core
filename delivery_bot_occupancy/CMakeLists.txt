cmake_minimum_required(VERSION 3.8)
project(delivery_bot_occupancy)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)

add_library(occupancy_grid STATIC src/grid.cpp)
target_include_directories(occupancy_grid PUBLIC include)
target_compile_features(occupancy_grid PUBLIC cxx_std_17)

add_executable(occupancy src/occupancy_node.cpp)
target_compile_features(occupancy PRIVATE cxx_std_17)
target_link_libraries(occupancy occupancy_grid rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS}
  ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS} ${tf2_msgs_TARGETS})

install(TARGETS occupancy DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_occupancy_grid test/test_grid.cpp)
  target_link_libraries(test_occupancy_grid occupancy_grid)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_occupancy_node test/test_node.py
    ENV OCCUPANCY_EXECUTABLE=$<TARGET_FILE:occupancy> TIMEOUT 60)
endif()

ament_package()

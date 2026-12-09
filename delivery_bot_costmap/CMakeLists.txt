cmake_minimum_required(VERSION 3.8)
project(delivery_bot_costmap)

# Optimised by default: colcon passes no build type, and the updates have a time budget (< 50 ms global, < 5 ms local).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(delivery_bot_collision REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)

# Plain C++ library without ROS dependencies, so the planner and the controller can use it in-process.
add_library(${PROJECT_NAME} SHARED
  src/layers.cpp
  src/costmap2d.cpp
  src/update_barrier.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen delivery_bot_collision::delivery_bot_collision)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(costmap src/costmap_node.cpp)
target_link_libraries(costmap ${PROJECT_NAME} rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS}
  ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS} ${tf2_msgs_TARGETS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(costmap PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS costmap DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 delivery_bot_collision)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_layers.cpp
    test/test_costmap2d.cpp
    test/test_update_barrier.cpp
    test/test_performance.cpp
  )
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_costmap_node test/test_node.py
    ENV COSTMAP_EXECUTABLE=$<TARGET_FILE:costmap> TIMEOUT 60)
endif()

ament_package()

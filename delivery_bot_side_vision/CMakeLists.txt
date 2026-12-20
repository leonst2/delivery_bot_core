cmake_minimum_required(VERSION 3.8)
project(delivery_bot_side_vision)

# Optimised by default: colcon passes no build type, and the node processes every side camera frame.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(delivery_bot_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# Detection and ground projection without ROS (OpenCV + Eigen).
add_library(side_vision_core src/motion_detector.cpp src/ground_projector.cpp)
target_compile_features(side_vision_core PUBLIC cxx_std_17)
target_include_directories(side_vision_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(side_vision_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS})
set_target_properties(side_vision_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The node, as a library so the node test can run it in-process.
add_library(side_vision_ros src/side_vision_node.cpp)
target_compile_features(side_vision_ros PUBLIC cxx_std_17)
target_link_libraries(side_vision_ros PUBLIC side_vision_core rclcpp::rclcpp ${delivery_bot_interfaces_TARGETS}
  ${sensor_msgs_TARGETS} ${tf2_msgs_TARGETS})

add_executable(side_vision src/main.cpp)
target_link_libraries(side_vision side_vision_ros)

install(TARGETS side_vision DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/side_vision_eval DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS side_vision_core side_vision_ros EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_side_vision_core test/test_side_vision_core.cpp)
  target_link_libraries(test_side_vision_core side_vision_core)
  ament_add_gtest(test_side_vision_node test/test_side_vision_node.cpp TIMEOUT 120)
  target_link_libraries(test_side_vision_node side_vision_ros)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 OpenCV rclcpp delivery_bot_interfaces sensor_msgs tf2_msgs)
ament_package()

cmake_minimum_required(VERSION 3.8)
project(delivery_bot_description_publisher)

# Optimised by default: colcon passes no build type, and the node publishes the joint transforms on every
# /joint_states message.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# URDF parsing and joint transforms without ROS (tinyxml2 + Eigen).
add_library(description_core src/urdf_model.cpp src/kinematics.cpp)
target_compile_features(description_core PUBLIC cxx_std_17)
target_include_directories(description_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(description_core PUBLIC Eigen3::Eigen tinyxml2::tinyxml2)
set_target_properties(description_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The node, as a library so the node test can run it in-process.
add_library(description_ros src/description_publisher_node.cpp)
target_compile_features(description_ros PUBLIC cxx_std_17)
target_link_libraries(description_ros PUBLIC description_core rclcpp::rclcpp ament_index_cpp::ament_index_cpp
  ${delivery_bot_interfaces_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  ${tf2_msgs_TARGETS})

add_executable(description_publisher src/main.cpp)
target_link_libraries(description_publisher description_ros)

install(TARGETS description_publisher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS description_core description_ros EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}_core test/test_urdf_model.cpp test/test_kinematics.cpp)
  target_link_libraries(test_${PROJECT_NAME}_core description_core ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_${PROJECT_NAME}_node test/test_description_publisher_node.cpp TIMEOUT 120)
  target_link_libraries(test_${PROJECT_NAME}_node description_ros)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 tinyxml2 ament_index_cpp rclcpp delivery_bot_interfaces geometry_msgs sensor_msgs
  std_msgs tf2_msgs)
ament_package()

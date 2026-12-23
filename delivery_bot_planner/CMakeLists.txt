cmake_minimum_required(VERSION 3.8)
project(delivery_bot_planner)

# Optimised by default: colcon passes no build type, and planning has time limits (< 1 s for 95 % of queries).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(delivery_bot_geometry REQUIRED)
find_package(delivery_bot_collision REQUIRED)
find_package(delivery_bot_costmap REQUIRED)
find_package(delivery_bot_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# No fused multiply-add contraction: byte-identical paths on ARM64 and x86_64 (same as the libraries).
set(DELIVERY_BOT_PLANNER_FLAGS "")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(DELIVERY_BOT_PLANNER_FLAGS -Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

# The search itself, without ROS: tested on its own.
add_library(planner_core SHARED
  src/coarse_route.cpp
  src/heuristic.cpp
  src/hybrid_astar.cpp
  src/replan.cpp
  src/route_guide.cpp
  src/planar_tf.cpp
  src/resample.cpp
  src/path_metrics.cpp
  src/smoothing.cpp
  src/start_escape.cpp
)
target_include_directories(planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(planner_core PUBLIC
  Eigen3::Eigen
  delivery_bot_geometry::delivery_bot_geometry
  delivery_bot_collision::delivery_bot_collision
  delivery_bot_costmap::delivery_bot_costmap
)
target_compile_features(planner_core PUBLIC cxx_std_17)
target_compile_options(planner_core PRIVATE ${DELIVERY_BOT_PLANNER_FLAGS})

# The ROS node as a library, so the node test can run it in-process.
add_library(planner_node SHARED src/planner_node.cpp)
target_link_libraries(planner_node PUBLIC
  planner_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${delivery_bot_interfaces_TARGETS}
)
target_compile_options(planner_node PRIVATE ${DELIVERY_BOT_PLANNER_FLAGS})

add_executable(planner src/main.cpp)
target_compile_options(planner PRIVATE ${DELIVERY_BOT_PLANNER_FLAGS})
target_link_libraries(planner planner_node)

install(TARGETS planner_core planner_node
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS planner DESTINATION lib/${PROJECT_NAME})

# Step segmentation for the Python executive (delivery_bot_core#21): delivery_bot_planner.steps.
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_planner_core
    test/test_heuristic.cpp
    test/test_hybrid_astar.cpp
    test/test_replan.cpp
    test/test_planar_tf.cpp
    test/test_resample.cpp
    test/test_path_metrics.cpp
    test/test_smoothing.cpp
    test/test_benchmark.cpp
    test/test_coarse_route.cpp
    test/test_route_guide.cpp
    test/test_start_escape.cpp
    test/test_zone_clearance.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_planner_core planner_core)
  # The chunked Augsburg maps of delivery_bot_map_server (delivery_bot_core#73); their tests skip if a file is absent.
  target_compile_definitions(test_planner_core PRIVATE
    AUGSBURG_COARSE_PGM="${CMAKE_CURRENT_SOURCE_DIR}/../delivery_bot_map_server/maps/augsburg/coarse.pgm"
    AUGSBURG_LARGE_MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../delivery_bot_map_server/maps/augsburg_large"
    AUGSBURG_OLDTOWN_MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../delivery_bot_map_server/maps/augsburg_oldtown")
  target_compile_options(test_planner_core PRIVATE ${DELIVERY_BOT_PLANNER_FLAGS})

  ament_add_gtest(test_planner_node test/test_planner_node.cpp TIMEOUT 120)
  target_link_libraries(test_planner_node planner_node)
  target_compile_options(test_planner_node PRIVATE ${DELIVERY_BOT_PLANNER_FLAGS})

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_steps test/test_steps.py)
endif()

ament_package()

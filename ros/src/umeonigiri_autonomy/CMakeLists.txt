cmake_minimum_required(VERSION 3.16)
project(umeonigiri_autonomy CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic $<$<NOT:$<CONFIG:Debug>>:-O3>)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

option(MEISTER_ENABLE_PCH "Enable precompiled headers for faster C++ builds" ON)

add_library(map_generator src/map_generator.cpp)
target_include_directories(map_generator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(map_generator PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # Disable FMA contraction so half-cell boundary rounding matches golden nav_world.pgm.
  target_compile_options(map_generator PRIVATE -ffp-contract=off)
endif()

add_library(waypoint_tour src/waypoint_tour.cpp)
target_include_directories(waypoint_tour PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(waypoint_tour PUBLIC cxx_std_17)

add_library(umeonigiri_nav_core SHARED
  src/shortest_smooth_planner_core.cpp
  src/planner_grid_utils.cpp
  src/jps_search.cpp
  src/g2_fillet_smoother.cpp
  src/planner_path_postprocess.cpp
  src/exact_path_tracker_core.cpp
  src/tracker_velocity_profile.cpp
  src/tracker_kinematics_guard.cpp
  src/tracker_steer_gate.cpp
  src/tracker_config_sanitize.cpp
  src/forward_clearance_checker.cpp)
target_include_directories(umeonigiri_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(umeonigiri_nav_core PUBLIC cxx_std_17)

add_library(umeonigiri_nav_plugins SHARED
  src/shortest_smooth_planner_plugin.cpp
  src/exact_path_tracker_plugin.cpp)
target_link_libraries(umeonigiri_nav_plugins umeonigiri_nav_core)
ament_target_dependencies(umeonigiri_nav_plugins
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util pluginlib tf2 tf2_ros tf2_geometry_msgs nav_msgs geometry_msgs std_msgs)
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

add_executable(nav_mode_manager src/nav_mode_manager_main.cpp)
ament_target_dependencies(nav_mode_manager rclcpp std_msgs std_srvs lifecycle_msgs nav2_msgs)

add_library(active_suspension_core src/active_suspension_core.cpp)
target_include_directories(active_suspension_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(active_suspension_core PUBLIC cxx_std_17)
set_target_properties(active_suspension_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(umeonigiri_autonomy_components SHARED
  src/nav_mode_manager_main.cpp
  src/active_suspension_controller_main.cpp
  src/nav2_tf_gate.cpp)
target_compile_definitions(umeonigiri_autonomy_components PRIVATE UMEONIGIRI_COMPONENT_ONLY)
target_link_libraries(umeonigiri_autonomy_components active_suspension_core)
ament_target_dependencies(umeonigiri_autonomy_components
  rclcpp rclcpp_components std_msgs std_srvs lifecycle_msgs geometry_msgs nav_msgs sensor_msgs nav2_msgs tf2 tf2_ros)
rclcpp_components_register_nodes(umeonigiri_autonomy_components
  "umeonigiri_autonomy::NavModeManager"
  "umeonigiri_autonomy::ActiveSuspensionControllerNode"
  "umeonigiri_autonomy::Nav2TfGate")

add_executable(chassis_4ws_gazebo_bridge src/chassis_4ws_gazebo_bridge_main.cpp)
target_include_directories(chassis_4ws_gazebo_bridge PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(chassis_4ws_gazebo_bridge rclcpp geometry_msgs sensor_msgs std_msgs)

add_executable(active_suspension_controller src/active_suspension_controller_main.cpp)
target_link_libraries(active_suspension_controller active_suspension_core)
ament_target_dependencies(active_suspension_controller rclcpp geometry_msgs nav_msgs sensor_msgs)

add_executable(generate_map src/generate_map_main.cpp)
target_link_libraries(generate_map map_generator)

add_executable(waypoint_follower src/waypoint_follower_main.cpp)
target_link_libraries(waypoint_follower waypoint_tour)
ament_target_dependencies(waypoint_follower rclcpp rclcpp_action nav2_msgs)

if(MEISTER_ENABLE_PCH)
  target_precompile_headers(umeonigiri_nav_plugins PRIVATE
    <algorithm>
    <cmath>
    <memory>
    <string>
    <vector>
    <rclcpp/rclcpp.hpp>
    <rclcpp_lifecycle/lifecycle_node.hpp>
    <nav2_core/controller.hpp>
    <nav2_core/global_planner.hpp>
    <nav2_costmap_2d/costmap_2d_ros.hpp>
    <geometry_msgs/msg/pose_stamped.hpp>
    <nav_msgs/msg/path.hpp>
  )
  target_precompile_headers(umeonigiri_autonomy_components PRIVATE
    <algorithm>
    <chrono>
    <memory>
    <string>
    <vector>
    <rclcpp/rclcpp.hpp>
    <rclcpp_components/register_node_macro.hpp>
    <tf2_ros/buffer.h>
    <tf2_ros/transform_listener.h>
    <geometry_msgs/msg/twist.hpp>
    <nav_msgs/msg/odometry.hpp>
    <sensor_msgs/msg/imu.hpp>
    <std_msgs/msg/string.hpp>
  )
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS umeonigiri_nav_core umeonigiri_nav_plugins umeonigiri_autonomy_components
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)
install(TARGETS generate_map waypoint_follower nav_mode_manager chassis_4ws_gazebo_bridge active_suspension_controller
        DESTINATION lib/${PROJECT_NAME})
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config urdf worlds maps scripts
        DESTINATION share/${PROJECT_NAME})

add_executable(bench_autonomy_hotpaths test/bench_autonomy_hotpaths.cpp)
target_include_directories(bench_autonomy_hotpaths PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
target_link_libraries(bench_autonomy_hotpaths umeonigiri_nav_core)
install(TARGETS bench_autonomy_hotpaths DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vision_target test/test_vision_target.py)
  ament_add_pytest_test(test_stable_drive_launch test/test_stable_drive_launch.py)
  ament_add_pytest_test(test_static_accuracy test/test_static_accuracy.py)
  ament_add_gtest(test_map_generator test/test_map_generator.cpp)
  target_link_libraries(test_map_generator map_generator)
  target_compile_definitions(test_map_generator PRIVATE
    MAP_GOLDEN_PATH="${CMAKE_CURRENT_SOURCE_DIR}/maps/nav_world.pgm")

  ament_add_gtest(test_waypoint_tour test/test_waypoint_tour.cpp)
  target_link_libraries(test_waypoint_tour waypoint_tour)

  ament_add_gtest(test_nav_core test/test_nav_core.cpp)
  target_link_libraries(test_nav_core umeonigiri_nav_core)

  ament_add_gtest(test_forward_clearance_checker test/test_forward_clearance_checker.cpp)
  target_link_libraries(test_forward_clearance_checker umeonigiri_nav_core)

  ament_add_gtest(test_precision_ctrl test/test_precision_ctrl.cpp)
  target_link_libraries(test_precision_ctrl umeonigiri_nav_core)

  ament_add_gtest(test_nav_plugins test/test_nav_plugins.cpp)
  ament_target_dependencies(test_nav_plugins
    rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d pluginlib tf2_ros geometry_msgs nav_msgs std_msgs)

  ament_add_gtest(test_active_suspension_core test/test_active_suspension_core.cpp)
  target_link_libraries(test_active_suspension_core active_suspension_core)

  ament_add_gtest(test_chassis_4ws_kinematics test/test_chassis_4ws_kinematics.cpp)
  target_include_directories(test_chassis_4ws_kinematics PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(umeonigiri_moveit_config)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(umeonigiri_arm_kinematics REQUIRED)
include_directories(${umeonigiri_arm_kinematics_INCLUDE_DIRS})

option(MEISTER_ENABLE_PCH "Enable precompiled headers for faster C++ builds" ON)

# 1. C++ Gazebo Harmonic bridge + strict 3D grasp verifier
add_executable(arm_gazebo_bridge src/arm_gazebo_bridge.cpp)
target_include_directories(arm_gazebo_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(arm_gazebo_bridge
  rclcpp rclcpp_action control_msgs geometry_msgs nav_msgs sensor_msgs std_msgs tf2_msgs)

# 2. C++ ESP32 serial bridge (mode:=real)
add_executable(arm_serial_bridge src/arm_serial_bridge.cpp)
target_include_directories(arm_serial_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(arm_serial_bridge
  rclcpp rclcpp_action control_msgs sensor_msgs std_msgs)

# 3. C++ OpenCV color-agnostic visual landmark & YOLO sub-pixel refiner
add_executable(sim_target_detector src/sim_target_detector.cpp)
target_include_directories(sim_target_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sim_target_detector ${OpenCV_LIBS})
ament_target_dependencies(sim_target_detector
  rclcpp nav_msgs sensor_msgs std_msgs tf2_msgs tf2_ros vision_msgs)

# 4. C++ eye-in-hand autonomous pick-and-place orchestrator (60 Hz RViz + analytical IK/LIN)
# Compile auto_grasp_node.cpp once into the component library and generate the standalone
# executable wrapper via rclcpp_components_register_node (halves compile time).
add_library(auto_grasp_node_component SHARED src/auto_grasp_node.cpp)
target_compile_definitions(auto_grasp_node_component PRIVATE UMEONIGIRI_COMPONENT_ONLY)
target_include_directories(auto_grasp_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(auto_grasp_node_component ${OpenCV_LIBS})
ament_target_dependencies(auto_grasp_node_component
  rclcpp rclcpp_action rclcpp_components control_msgs geometry_msgs moveit_msgs nav2_msgs nav_msgs
  sensor_msgs std_msgs std_srvs tf2_msgs tf2_ros trajectory_msgs vision_msgs visualization_msgs)
rclcpp_components_register_node(auto_grasp_node_component
  PLUGIN "umeonigiri_moveit_config::AutoGraspNode"
  EXECUTABLE auto_grasp_node)

if(MEISTER_ENABLE_PCH)
  target_precompile_headers(auto_grasp_node_component PRIVATE
    <algorithm>
    <array>
    <atomic>
    <chrono>
    <cmath>
    <deque>
    <future>
    <memory>
    <mutex>
    <optional>
    <sstream>
    <string>
    <thread>
    <unordered_map>
    <vector>
    <rclcpp/rclcpp.hpp>
    <rclcpp_action/rclcpp_action.hpp>
    <control_msgs/action/follow_joint_trajectory.hpp>
    <control_msgs/action/gripper_command.hpp>
    <geometry_msgs/msg/pose_stamped.hpp>
    <geometry_msgs/msg/twist.hpp>
    <moveit_msgs/msg/display_robot_state.hpp>
    <nav2_msgs/action/navigate_to_pose.hpp>
    <nav_msgs/msg/occupancy_grid.hpp>
    <nav_msgs/msg/odometry.hpp>
    <nav_msgs/msg/path.hpp>
    <sensor_msgs/msg/joint_state.hpp>
    <std_msgs/msg/bool.hpp>
    <std_msgs/msg/string.hpp>
    <std_srvs/srv/set_bool.hpp>
    <std_srvs/srv/trigger.hpp>
    <tf2_ros/buffer.h>
    <tf2_ros/transform_listener.h>
    <trajectory_msgs/msg/joint_trajectory.hpp>
    <vision_msgs/msg/detection2_d_array.hpp>
    <visualization_msgs/msg/marker_array.hpp>
  )
  target_precompile_headers(arm_gazebo_bridge PRIVATE
    <rclcpp/rclcpp.hpp>
    <rclcpp_action/rclcpp_action.hpp>
    <control_msgs/action/follow_joint_trajectory.hpp>
    <geometry_msgs/msg/pose_stamped.hpp>
    <sensor_msgs/msg/joint_state.hpp>
  )
  target_precompile_headers(sim_target_detector PRIVATE
    <rclcpp/rclcpp.hpp>
    <opencv2/core.hpp>
    <opencv2/imgproc.hpp>
    <sensor_msgs/msg/image.hpp>
    <vision_msgs/msg/detection2_d_array.hpp>
    <tf2_ros/buffer.h>
    <tf2_ros/transform_listener.h>
  )
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_grasp_core test/test_grasp_core.cpp)
  if(TARGET test_grasp_core)
    target_include_directories(test_grasp_core PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(test_grasp_core ${OpenCV_LIBS})
  endif()

  ament_add_gtest(test_vision_hybrid test/test_vision_hybrid.cpp)
  if(TARGET test_vision_hybrid)
    target_include_directories(test_vision_hybrid PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(test_vision_hybrid ${OpenCV_LIBS})
  endif()
endif()

install(TARGETS
  arm_gazebo_bridge
  arm_serial_bridge
  sim_target_detector
  auto_grasp_node
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  auto_grasp_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(FILES .setup_assistant
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

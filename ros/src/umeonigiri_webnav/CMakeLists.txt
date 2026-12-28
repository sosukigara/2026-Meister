cmake_minimum_required(VERSION 3.16)
project(umeonigiri_webnav CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(umeonigiri_arm_kinematics REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(nlohmann_json REQUIRED)
find_package(ZLIB REQUIRED)

option(MEISTER_ENABLE_PCH "Enable precompiled headers for faster C++ builds" ON)

# cpp-httplib は CMake config を同梱しない (0.14.3 時点) ので pkg-config で引く。
# libserial を引く umeonigiri_serial_bridge と同じ流儀。
find_package(PkgConfig REQUIRED)
pkg_check_modules(HTTPLIB REQUIRED IMPORTED_TARGET cpp-httplib)

add_library(umeonigiri_webnav_core SHARED
  src/arm_routes.cpp
  src/arm_worker.cpp
  src/robot_model_routes.cpp
  src/command_routes.cpp
  src/command_worker.cpp
  src/coverage_planner.cpp
  src/estop_routes.cpp
  src/estop_worker.cpp
  src/gamepad_mapping.cpp
  src/gamepad_routes.cpp
  src/gamepad_worker.cpp
  src/http_app.cpp
  src/http_support.cpp
  src/linux_joystick.cpp
  src/map_cache.cpp
  src/map_store.cpp
  src/mode_worker.cpp
  src/manual_arm_controller.cpp
  src/map_listener.cpp
  src/nav_worker.cpp
  src/param_routes.cpp
  src/param_worker.cpp
  src/rosbag_routes.cpp
  src/rosbag_worker.cpp
  src/teleop_routes.cpp
  src/teleop_worker.cpp
  src/vision_cache.cpp
  src/vision_listener.cpp
  src/vision_routes.cpp
  src/webui_bind.cpp
)
target_compile_features(umeonigiri_webnav_core PUBLIC cxx_std_17)
target_include_directories(umeonigiri_webnav_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(umeonigiri_webnav_core
  rclcpp rclcpp_action nav_msgs geometry_msgs tf2_msgs lifecycle_msgs nav2_msgs
  ament_index_cpp sensor_msgs vision_msgs std_msgs std_srvs rcl_interfaces
  control_msgs trajectory_msgs umeonigiri_arm_kinematics)
target_link_libraries(umeonigiri_webnav_core
  ${OpenCV_LIBS}
  nlohmann_json::nlohmann_json
  ZLIB::ZLIB
  PkgConfig::HTTPLIB
)
if(MEISTER_ENABLE_PCH)
  target_precompile_headers(umeonigiri_webnav_core PRIVATE
    <algorithm>
    <atomic>
    <chrono>
    <functional>
    <memory>
    <mutex>
    <optional>
    <sstream>
    <string>
    <thread>
    <unordered_map>
    <vector>
    <httplib.h>
    <nlohmann/json.hpp>
    <opencv2/core.hpp>
    <opencv2/imgcodecs.hpp>
    <opencv2/imgproc.hpp>
    <rclcpp/rclcpp.hpp>
  )
endif()


# `ros2 run umeonigiri_webnav umeonigiri_webnav_server` と
# launch/umeonigiri_webnav.launch.py が入口。
add_executable(umeonigiri_webnav_server src/umeonigiri_webnav_server.cpp)
target_link_libraries(umeonigiri_webnav_server umeonigiri_webnav_core)

add_library(umeonigiri_webnav_component SHARED src/webnav_component.cpp)
target_compile_features(umeonigiri_webnav_component PUBLIC cxx_std_17)
ament_target_dependencies(umeonigiri_webnav_component rclcpp rclcpp_components ament_index_cpp)
target_link_libraries(umeonigiri_webnav_component umeonigiri_webnav_core)
rclcpp_components_register_nodes(umeonigiri_webnav_component "umeonigiri_webnav::WebnavNode")

install(TARGETS umeonigiri_webnav_core umeonigiri_webnav_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS umeonigiri_webnav_server
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY webui DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_map_cache test/test_map_cache.cpp)
  target_link_libraries(test_map_cache umeonigiri_webnav_core)

  ament_add_gtest(test_map_store test/test_map_store.cpp)
  target_link_libraries(test_map_store umeonigiri_webnav_core)

  ament_add_gtest(test_map_listener test/test_map_listener.cpp)
  target_link_libraries(test_map_listener umeonigiri_webnav_core)

  ament_add_gtest(test_vision_cache test/test_vision_cache.cpp)
  target_link_libraries(test_vision_cache umeonigiri_webnav_core)

  ament_add_gtest(test_http_app test/test_http_app.cpp)
  target_link_libraries(test_http_app umeonigiri_webnav_core)
  # HTTP 面の test は install 前のソースツリーを配る。ROS を起動せずに済ませる。
  target_compile_definitions(test_http_app PRIVATE
    UMEONIGIRI_WEBUI_DIR="${CMAKE_CURRENT_SOURCE_DIR}/webui"
  )

  ament_add_gtest(test_vision_routes test/test_vision_routes.cpp)
  target_link_libraries(test_vision_routes umeonigiri_webnav_core)
  target_compile_definitions(test_vision_routes PRIVATE
    UMEONIGIRI_WEBUI_DIR="${CMAKE_CURRENT_SOURCE_DIR}/webui"
  )

  ament_add_gtest(test_param_routes test/test_param_routes.cpp)
  target_link_libraries(test_param_routes umeonigiri_webnav_core)
  target_compile_definitions(test_param_routes PRIVATE
    UMEONIGIRI_WEBUI_DIR="${CMAKE_CURRENT_SOURCE_DIR}/webui"
  )

  ament_add_gtest(test_arm_routes test/test_arm_routes.cpp)
  target_link_libraries(test_arm_routes umeonigiri_webnav_core)

  ament_add_gtest(test_arm_manual test/test_arm_manual.cpp)
  target_link_libraries(test_arm_manual umeonigiri_webnav_core)

  ament_add_gtest(test_rosbag_routes test/test_rosbag_routes.cpp)
  target_link_libraries(test_rosbag_routes umeonigiri_webnav_core)

  ament_add_gtest(test_coverage_planner test/test_coverage_planner.cpp)
  target_link_libraries(test_coverage_planner umeonigiri_webnav_core)

  ament_add_gtest(test_nav_worker test/test_nav_worker.cpp)
  target_link_libraries(test_nav_worker umeonigiri_webnav_core)

  ament_add_gtest(test_command_routes test/test_command_routes.cpp)
  target_link_libraries(test_command_routes umeonigiri_webnav_core)

  ament_add_gtest(test_teleop_routes test/test_teleop_routes.cpp)
  target_link_libraries(test_teleop_routes umeonigiri_webnav_core)

  ament_add_gtest(test_gamepad_mapping test/test_gamepad_mapping.cpp)
  target_link_libraries(test_gamepad_mapping umeonigiri_webnav_core)

  ament_add_gtest(test_gamepad_routes test/test_gamepad_routes.cpp)
  target_link_libraries(test_gamepad_routes umeonigiri_webnav_core)

  ament_add_gtest(test_webui_bind test/test_webui_bind.cpp)
  target_link_libraries(test_webui_bind umeonigiri_webnav_core)

  ament_add_gtest(test_estop_routes test/test_estop_routes.cpp)
  target_link_libraries(test_estop_routes umeonigiri_webnav_core)

  set_tests_properties(test_command_routes test_teleop_routes test_estop_routes
    PROPERTIES ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_export_include_directories(include)
ament_export_libraries(umeonigiri_webnav_core)
ament_export_dependencies(rclcpp rclcpp_action nav_msgs sensor_msgs vision_msgs
  geometry_msgs tf2_msgs lifecycle_msgs nav2_msgs ament_index_cpp std_msgs std_srvs
  rcl_interfaces control_msgs trajectory_msgs umeonigiri_arm_kinematics OpenCV nlohmann_json)

ament_package()

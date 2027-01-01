cmake_minimum_required(VERSION 3.16)
project(umeonigiri_serial_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SERIAL REQUIRED IMPORTED_TARGET libserial)
# The interface target must be ${PROJECT_NAME}: runtime typesupport dispatch
# derives library names from the package name. The main-board executable is
# built as umeonigiri_serial_bridge_node (OUTPUT_NAME kept, output in ./bin
# so its file does not collide with the Ninja phony interface target).
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/FocBoardState.msg
  msg/FocDebug.msg
  msg/FocFaultEvent.msg
  msg/FocCommand.msg
  DEPENDENCIES std_msgs)

option(MEISTER_ENABLE_PCH "Enable precompiled headers for faster C++ builds" ON)

# Include firmware protocol headers directly (firmware is a PlatformIO tree, not an ament package).
set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/main_board")
set(M5IMU_FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/m5stack_imu")
set(FOC_FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware/foc_sensorless")

add_library(meister_proto STATIC
  ${FIRMWARE_DIR}/src/meister_protocol.cpp)
target_include_directories(meister_proto SYSTEM PUBLIC
  ${FIRMWARE_DIR}/include)

add_library(m5stack_imu_proto STATIC
  ${M5IMU_FIRMWARE_DIR}/src/imu_protocol.cpp)
target_include_directories(m5stack_imu_proto SYSTEM PUBLIC
  ${M5IMU_FIRMWARE_DIR}/include)

add_library(umeonigiri_serial_bridge_core STATIC
  src/bridge_core.cpp
  src/comm_check.cpp
  src/feedback.cpp
  src/feedback_hz_measure.cpp
  src/foc_bridge_core.cpp
  src/frames.cpp
  src/m5stack_imu_parser.cpp
  ${FOC_FIRMWARE_DIR}/src/sl_protocol.cpp
  src/kinematics.cpp
  src/port_name.cpp
  src/safety_supervisor.cpp
  src/serial_link.cpp
  src/stream_parser.cpp)
target_include_directories(umeonigiri_serial_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${FOC_FIRMWARE_DIR}/include)
target_link_libraries(umeonigiri_serial_bridge_core
  PUBLIC meister_proto m5stack_imu_proto
  PRIVATE PkgConfig::SERIAL)
set_target_properties(meister_proto m5stack_imu_proto umeonigiri_serial_bridge_core
  PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(umeonigiri_serial_bridge_node
  src/serial_bridge_node.cpp
  src/odometry_publisher.cpp
  src/feedback_publisher.cpp)
target_link_libraries(umeonigiri_serial_bridge_node
  PRIVATE umeonigiri_serial_bridge_core rclcpp::rclcpp
          ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
          ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${tf2_msgs_TARGETS}
          ${diagnostic_msgs_TARGETS})
set_target_properties(umeonigiri_serial_bridge_node PROPERTIES
  OUTPUT_NAME umeonigiri_serial_bridge
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/bin)

add_executable(umeonigiri_comm_check src/comm_check_main.cpp)
target_link_libraries(umeonigiri_comm_check PRIVATE umeonigiri_serial_bridge_core)

add_executable(umeonigiri_hz_measure src/feedback_hz_measure_main.cpp)
target_link_libraries(umeonigiri_hz_measure PRIVATE umeonigiri_serial_bridge_core)

add_executable(umeonigiri_foc_bridge src/foc_bridge_node.cpp)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(umeonigiri_foc_bridge
  PRIVATE umeonigiri_serial_bridge_core rclcpp::rclcpp
          ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS}
          ${std_msgs_TARGETS} "${cpp_typesupport_target}")

add_executable(umeonigiri_imu_bridge src/imu_bridge_node.cpp)
target_link_libraries(umeonigiri_imu_bridge
  PRIVATE umeonigiri_serial_bridge_core rclcpp::rclcpp ${sensor_msgs_TARGETS})

add_library(umeonigiri_serial_bridge_components SHARED
  src/serial_bridge_node.cpp
  src/imu_bridge_node.cpp
  src/odometry_publisher.cpp
  src/feedback_publisher.cpp)
target_compile_definitions(umeonigiri_serial_bridge_components PRIVATE UMEONIGIRI_COMPONENT_ONLY)
target_link_libraries(umeonigiri_serial_bridge_components
  PRIVATE umeonigiri_serial_bridge_core rclcpp::rclcpp rclcpp_components::component
          ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
          ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${tf2_msgs_TARGETS}
          ${diagnostic_msgs_TARGETS})
rclcpp_components_register_nodes(umeonigiri_serial_bridge_components
  "umeonigiri_serial_bridge::SerialBridgeNode"
  "umeonigiri_serial_bridge::ImuBridgeNode")
if(MEISTER_ENABLE_PCH)
  target_precompile_headers(umeonigiri_serial_bridge_components PRIVATE
    <rclcpp/rclcpp.hpp>
    <geometry_msgs/msg/twist.hpp>
    <nav_msgs/msg/odometry.hpp>
    <sensor_msgs/msg/imu.hpp>
    <tf2_msgs/msg/tf_message.hpp>
  )
endif()

install(TARGETS umeonigiri_serial_bridge_node umeonigiri_foc_bridge umeonigiri_imu_bridge umeonigiri_comm_check umeonigiri_hz_measure
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS umeonigiri_serial_bridge_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol umeonigiri_serial_bridge_core)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics umeonigiri_serial_bridge_core)
  ament_add_gtest(test_comm_check test/test_comm_check.cpp)
  target_link_libraries(test_comm_check umeonigiri_serial_bridge_core)
  ament_add_gtest(test_hz_measure test/test_hz_measure.cpp)
  target_link_libraries(test_hz_measure umeonigiri_serial_bridge_core)
  ament_add_gtest(test_bridge_core test/test_bridge_core.cpp)
  target_link_libraries(test_bridge_core umeonigiri_serial_bridge_core)
  ament_add_gtest(test_serial_link test/test_serial_link.cpp)
  target_link_libraries(test_serial_link umeonigiri_serial_bridge_core)
  ament_add_gtest(test_odometry test/test_odometry.cpp)
  target_link_libraries(test_odometry umeonigiri_serial_bridge_core)
  # Header-only target; includes death tests for main() exit paths.
  ament_add_gtest(test_cli_number test/test_cli_number.cpp)
  target_link_libraries(test_cli_number umeonigiri_serial_bridge_core)
  ament_add_gtest(test_foc_bridge_core test/test_foc_bridge_core.cpp)
  target_link_libraries(test_foc_bridge_core umeonigiri_serial_bridge_core)
  ament_add_gtest(test_m5stack_imu_parser test/test_m5stack_imu_parser.cpp)
  target_link_libraries(test_m5stack_imu_parser umeonigiri_serial_bridge_core)
  ament_add_gtest(test_sl_protocol test/test_sl_protocol.cpp)
  target_link_libraries(test_sl_protocol umeonigiri_serial_bridge_core)
  ament_add_gtest(test_safety_supervisor test/test_safety_supervisor.cpp)
  target_link_libraries(test_safety_supervisor umeonigiri_serial_bridge_core)
endif()

ament_package()

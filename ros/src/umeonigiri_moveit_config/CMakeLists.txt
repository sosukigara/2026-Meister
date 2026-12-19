cmake_minimum_required(VERSION 3.8)
project(umeonigiri_moveit_config)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic $<$<NOT:$<CONFIG:Debug>>:-O3>)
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
add_executable(auto_grasp_node src/auto_grasp_node.cpp)
target_include_directories(auto_grasp_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(auto_grasp_node ${OpenCV_LIBS})
ament_target_dependencies(auto_grasp_node
  rclcpp rclcpp_action control_msgs geometry_msgs moveit_msgs nav2_msgs nav_msgs
  sensor_msgs std_msgs std_srvs tf2_msgs tf2_ros trajectory_msgs vision_msgs visualization_msgs)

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
rclcpp_components_register_nodes(auto_grasp_node_component
  "umeonigiri_moveit_config::AutoGraspNode")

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

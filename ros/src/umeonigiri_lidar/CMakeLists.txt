cmake_minimum_required(VERSION 3.10)
project(umeonigiri_lidar)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Compile d500_node.cpp once into the component library and generate the standalone
# executable wrapper via rclcpp_components_register_node (halves compile time).
add_library(d500_node_component SHARED
  src/d500_node.cpp
)
target_compile_definitions(d500_node_component PRIVATE UMEONIGIRI_COMPONENT_ONLY)
target_include_directories(d500_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${rclcpp_INCLUDE_DIRS}
  ${rclcpp_components_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${nav_msgs_INCLUDE_DIRS}
)
target_link_libraries(d500_node_component
  ${rclcpp_LIBRARIES}
  ${rclcpp_components_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${nav_msgs_LIBRARIES}
)
rclcpp_components_register_node(d500_node_component
  PLUGIN "D500Node"
  EXECUTABLE d500_node)

install(TARGETS
  d500_node
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  d500_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

add_executable(bench_scan_processor test/bench_scan_processor.cpp)
target_include_directories(bench_scan_processor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
install(TARGETS bench_scan_processor DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_processor test/test_scan_processor.cpp)
  target_include_directories(test_scan_processor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_d500_protocol test/test_d500_protocol.cpp)
  target_include_directories(test_d500_protocol PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_scan_limits test/test_scan_limits.cpp)
  target_include_directories(test_scan_limits PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_d500_sensor_sync test/test_d500_sensor_sync.cpp)
  target_include_directories(test_d500_sensor_sync PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_d500_sensor_sync rclcpp sensor_msgs nav_msgs)
endif()

ament_package()

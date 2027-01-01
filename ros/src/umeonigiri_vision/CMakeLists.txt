cmake_minimum_required(VERSION 3.16)
project(umeonigiri_vision CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(_DEFAULT_A76_TUNE OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|ARM64" AND EXISTS "/proc/device-tree/compatible")
  file(READ "/proc/device-tree/compatible" _DT_COMPAT)
  if(_DT_COMPAT MATCHES "rk3588")
    set(_DEFAULT_A76_TUNE ON)
  endif()
endif()
option(ENABLE_CORTEX_A76_TUNE "Enable -mcpu=cortex-a76 optimization on RK3588" ${_DEFAULT_A76_TUNE})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic $<$<NOT:$<CONFIG:Debug>>:-O3>)
  if(ENABLE_CORTEX_A76_TUNE AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|ARM64")
    add_compile_options($<$<NOT:$<CONFIG:Debug>>:-mcpu=cortex-a76>)
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio dnn)
find_package(onnxruntime_vendor REQUIRED)
# Web view: cpp-httplib は CMake config を同梱しないので pkg-config で引く
# (umeonigiri_webnav と同じ流儀)。
find_package(PkgConfig REQUIRED)
pkg_check_modules(HTTPLIB REQUIRED IMPORTED_TARGET cpp-httplib)
find_package(nlohmann_json REQUIRED)

option(MEISTER_ENABLE_PCH "Enable precompiled headers for faster C++ builds" ON)

add_library(umeonigiri_vision_core SHARED
  src/letterbox.cpp
  src/nms.cpp
  src/onnx_session.cpp
  src/yolo_detector.cpp
  src/hand_landmark_detector.cpp
  src/image_util.cpp
  src/draw.cpp
  src/target_selector.cpp
)
target_compile_definitions(umeonigiri_vision_core PRIVATE
  MEISTER_VISION_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)
target_compile_features(umeonigiri_vision_core PUBLIC cxx_std_17)
target_include_directories(umeonigiri_vision_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(umeonigiri_vision_core
  rclcpp sensor_msgs geometry_msgs vision_msgs ament_index_cpp)
target_link_libraries(umeonigiri_vision_core
  ${OpenCV_LIBS}
  onnxruntime::onnxruntime
)
if(MEISTER_ENABLE_PCH)
  target_precompile_headers(umeonigiri_vision_core PRIVATE
    <algorithm>
    <cmath>
    <memory>
    <string>
    <vector>
    <opencv2/core.hpp>
    <opencv2/imgproc.hpp>
    <opencv2/imgcodecs.hpp>
    <rclcpp/rclcpp.hpp>
    <sensor_msgs/msg/image.hpp>
    <vision_msgs/msg/detection2_d_array.hpp>
  )
endif()

set(VISION_EXECUTABLES
  detection_node
  hand_landmarks_node
  pc_camera
)
# 実行ファイル名とソース名が違うのは pc_camera だけ（ソースは Node 付き）。
set(VISION_SOURCES
  detection_node.cpp
  hand_landmarks_node.cpp
  pc_camera_node.cpp
)
list(LENGTH VISION_EXECUTABLES exe_count)
math(EXPR last "${exe_count} - 1")
foreach(i RANGE ${last})
  list(GET VISION_EXECUTABLES ${i} exe)
  list(GET VISION_SOURCES ${i} src)
  add_executable(${exe} src/${src})
  target_link_libraries(${exe} umeonigiri_vision_core)
endforeach()

install(TARGETS umeonigiri_vision_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS detection_node hand_landmarks_node pc_camera
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(vision_web src/vision_web_node.cpp)
target_link_libraries(vision_web
  umeonigiri_vision_core
  PkgConfig::HTTPLIB
  nlohmann_json::nlohmann_json
)
install(TARGETS vision_web DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
# librknnrt が無い環境でも configure が落ちないよう存在チェックで切り替える。
find_path(RKNN_INCLUDE_DIR rknn_api.h PATHS /usr/local/include/rknn /usr/include)
find_library(RKNN_LIBRARY NAMES rknnrt PATHS /usr/lib /usr/local/lib)
find_path(RGA_INCLUDE_DIR im2d.h PATHS /usr/include/rga /usr/local/include/rga /usr/include)
find_library(RGA_LIBRARY NAMES rga PATHS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu)
if(RKNN_INCLUDE_DIR AND RKNN_LIBRARY)
  include(CheckCXXSourceCompiles)
  set(CMAKE_REQUIRED_INCLUDES ${RKNN_INCLUDE_DIR})
  set(CMAKE_REQUIRED_LIBRARIES ${RKNN_LIBRARY})
  check_cxx_source_compiles("
    #include <rknn_api.h>
    int main() {
      rknn_context ctx = 0;
      rknn_tensor_mem* mem = nullptr;
      return rknn_mem_sync(ctx, mem, RKNN_MEMORY_SYNC_TO_DEVICE);
    }
  " HAVE_RKNN_MEM_SYNC)
  unset(CMAKE_REQUIRED_INCLUDES)
  unset(CMAKE_REQUIRED_LIBRARIES)

  add_executable(yolo_grasp_node
    src/yolo_grasp_node.cpp
    src/rknn_yolo.cpp
    src/rknn_fastsam.cpp
    src/rknn_fastsam_boxes.cpp)
  target_include_directories(yolo_grasp_node PRIVATE
    include ${RKNN_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(yolo_grasp_node
    ${OpenCV_LIBS} ${RKNN_LIBRARY} rclcpp::rclcpp
    ${sensor_msgs_TARGETS} ${vision_msgs_TARGETS} ${std_srvs_TARGETS}
    umeonigiri_vision_core)

  add_library(yolo_grasp_node_component SHARED
    src/yolo_grasp_node.cpp
    src/rknn_yolo.cpp
    src/rknn_fastsam.cpp
    src/rknn_fastsam_boxes.cpp)
  target_compile_definitions(yolo_grasp_node_component PRIVATE UMEONIGIRI_COMPONENT_ONLY)
  target_include_directories(yolo_grasp_node_component PRIVATE
    include ${RKNN_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
  ament_target_dependencies(yolo_grasp_node_component rclcpp rclcpp_components)
  target_link_libraries(yolo_grasp_node_component
    ${OpenCV_LIBS} ${RKNN_LIBRARY}
    ${sensor_msgs_TARGETS} ${vision_msgs_TARGETS} ${std_srvs_TARGETS}
    umeonigiri_vision_core)
  rclcpp_components_register_nodes(yolo_grasp_node_component
    "umeonigiri_vision::YoloGraspComponent")

  if(HAVE_RKNN_MEM_SYNC)
    target_compile_definitions(yolo_grasp_node PRIVATE HAVE_RKNN_MEM_SYNC)
    target_compile_definitions(yolo_grasp_node_component PRIVATE HAVE_RKNN_MEM_SYNC)
    message(STATUS "yolo_grasp_node: RKNN DMA ゼロコピー入力 (rknn_mem_sync) 有効")
  else()
    message(STATUS "yolo_grasp_node: librknnrt 1.x 互換モード (rknn_inputs_set 使用)")
  endif()
  if(RGA_INCLUDE_DIR AND RGA_LIBRARY)
    target_compile_definitions(yolo_grasp_node PRIVATE HAVE_LIBRGA)
    target_include_directories(yolo_grasp_node PRIVATE ${RGA_INCLUDE_DIR})
    target_link_libraries(yolo_grasp_node ${RGA_LIBRARY})
    target_compile_definitions(yolo_grasp_node_component PRIVATE HAVE_LIBRGA)
    target_include_directories(yolo_grasp_node_component PRIVATE ${RGA_INCLUDE_DIR})
    target_link_libraries(yolo_grasp_node_component ${RGA_LIBRARY})
    message(STATUS "yolo_grasp_node: RGA ハードウェア前処理 有効 (${RGA_LIBRARY})")
  else()
    message(STATUS "yolo_grasp_node: librga 未検出のため OpenCV フォールバック")
  endif()
  install(TARGETS yolo_grasp_node DESTINATION lib/${PROJECT_NAME})
  install(TARGETS yolo_grasp_node_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  message(STATUS "yolo_grasp_node: 有効 (RKNN ${RKNN_LIBRARY})")
else()
  message(STATUS "yolo_grasp_node: 無効 (librknnrt が見つからない)")
endif()

# models/ が無い fresh clone でも configure が落ちないよう EXISTS 付き。
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/models")
  install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
endif()

install(FILES config/coco_labels.txt
  DESTINATION share/${PROJECT_NAME}/config)
install(PROGRAMS scripts/download_model.py scripts/record_detections.py
  scripts/yolo_grasp_stream.py scripts/vision_view.sh
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_letterbox test/test_letterbox.cpp)
  target_link_libraries(test_letterbox umeonigiri_vision_core)

  ament_add_gtest(test_postprocess test/test_postprocess.cpp)
  target_link_libraries(test_postprocess umeonigiri_vision_core)

  ament_add_gtest(test_hand_landmarks test/test_hand_landmarks.cpp)
  target_link_libraries(test_hand_landmarks umeonigiri_vision_core)

  ament_add_gtest(test_image_util test/test_image_util.cpp)
  target_link_libraries(test_image_util umeonigiri_vision_core)

  ament_add_gtest(test_target_selector test/test_target_selector.cpp)
  target_link_libraries(test_target_selector umeonigiri_vision_core)

  ament_add_gtest(test_detection_msg test/test_detection_msg.cpp)
  target_link_libraries(test_detection_msg umeonigiri_vision_core)

  ament_add_gtest(test_publish_rate_gate test/test_publish_rate_gate.cpp)
  target_link_libraries(test_publish_rate_gate umeonigiri_vision_core)

  ament_add_gtest(test_box_center_filter test/test_box_center_filter.cpp)
  target_link_libraries(test_box_center_filter umeonigiri_vision_core)

  ament_add_gtest(test_multi_object_tracker test/test_multi_object_tracker.cpp)
  target_include_directories(test_multi_object_tracker PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(test_rknn_score_sum_guard test/test_rknn_score_sum_guard.cpp)
  target_include_directories(test_rknn_score_sum_guard PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(test_fastsam_decode_guard test/test_fastsam_decode_guard.cpp)
  target_include_directories(test_fastsam_decode_guard PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(test_vision_helpers test/test_vision_helpers.cpp)
  target_include_directories(test_vision_helpers PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_vision_helpers rclcpp)

  ament_add_gtest(test_cross_class_nms test/test_cross_class_nms.cpp)
  target_include_directories(test_cross_class_nms PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(test_image_enhancer test/test_image_enhancer.cpp)
  target_include_directories(test_image_enhancer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_image_enhancer ${OpenCV_LIBS})

  ament_add_gtest(test_grasp_estimator test/test_grasp_estimator.cpp)
  target_include_directories(test_grasp_estimator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_grasp_estimator ${OpenCV_LIBS})

  ament_add_gtest(test_box_background_filter test/test_box_background_filter.cpp)
  target_include_directories(test_box_background_filter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_box_background_filter ${OpenCV_LIBS})
endif()

ament_export_include_directories(include)
ament_export_libraries(umeonigiri_vision_core)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs vision_msgs
  ament_index_cpp OpenCV onnxruntime_vendor)

ament_package()
cmake_minimum_required(VERSION 3.8)
project(umeonigiri_moveit_config)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(test_eye_in_hand_grasp test/test_eye_in_hand_grasp.py)
endif()

install(DIRECTORY config launch scripts worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/arm_gazebo_bridge.py
  scripts/arm_ik_4dof.py
  scripts/arm_serial_bridge.py
  scripts/auto_grasp_node.py
  scripts/eye_in_hand_kinematics.py
  scripts/grasp_core.py
  scripts/grasp_visualizer.py
  scripts/planning_smoke.py
  scripts/sim_target_detector.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES .setup_assistant
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(umeonigiri_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description_frames test/test_description_frames.py)
endif()


install(DIRECTORY urdf meshes launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

# Resolved full-robot URDF (chassis + arm) for the WebUI 3D view; generated from the same xacro.
xacro_add_files(urdf/robot.urdf.xacro
  OUTPUT robot_full.urdf
  REMAP with_arm:=true attach_to_chassis:=true use_gazebo:=false
  TARGET robot_full_urdf
  INSTALL DESTINATION urdf
)

# Expose share/ so Gazebo resolves model://umeonigiri_description/meshes/*.stl.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gz_sim_resource_path.dsv.in")

ament_package()

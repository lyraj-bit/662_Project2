cmake_minimum_required(VERSION 3.8)
project(assem)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

install(DIRECTORY
    urdf
    meshes
    launch
    worlds
    config
    DESTINATION share/${PROJECT_NAME}/
    )

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(xacro REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ros2_control REQUIRED)

install(DIRECTORY
  urdf
  meshes
  launch
  worlds
  materials
  DESTINATION share/${PROJECT_NAME}/
  )

# install(
#   DIRECTORY include/assem
#   DESTINATION include
#   )

install(
  PROGRAMS
  launch/robot_description_publisher.py
  scripts/teleop_trajectory.py
  scripts/trace_curve.py
  scripts/robot_kinematics.py
  scripts/FK_IK_script.py
  scripts/replication.py
  DESTINATION lib/${PROJECT_NAME}
  )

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
endif()

ament_package()
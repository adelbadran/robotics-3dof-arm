cmake_minimum_required(VERSION 3.0.2)
project(robotics_3dof_arm)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  message_generation
)

add_message_files(
  FILES
  ArmStatus.msg
)

add_service_files(
  FILES
  MoveToPose.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/arm_controller_node.py
  scripts/user_commander_node.py
  scripts/fuzzy_core.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

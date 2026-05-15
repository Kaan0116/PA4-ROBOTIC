cmake_minimum_required(VERSION 3.0.2)
project(path_planner)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  duckietown_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  nodes/path_planner_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch src
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

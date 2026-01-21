cmake_minimum_required(VERSION 2.8.3)
project(fusion_agent)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  duckietown_msgs
  cv_bridge
)

catkin_package()

catkin_install_python(PROGRAMS
  src/fusion_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

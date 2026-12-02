cmake_minimum_required(VERSION 3.0.2)
project(nexus_radius_calibration)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  # any other dependencies
)

catkin_python_setup()

catkin_package(
  # INCLUDE_DIRS include
  # LIBRARIES nexus_radius_calibration
  CATKIN_DEPENDS rospy std_msgs
  # DEPENDS system_lib
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

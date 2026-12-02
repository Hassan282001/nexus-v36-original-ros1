cmake_minimum_required(VERSION 2.8.3)
project(swiftnav_ros)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS diagnostic_updater roscpp sensor_msgs std_srvs std_msgs tf nexus_pause_control actionlib ddynamic_reconfigure nexus_tf_broadcaster)

## System dependencies are found with CMake's conventions
#find_package(swiftnav REQUIRED)
find_library(SBP sbp)


set(CMAKE_CXX_STANDARD 17)
## Uncomment this if the package has a setup.py. This macro ensures
## modules and scripts declared therein get installed
# catkin_python_setup()

#######################################
## Declare ROS messages and services ##
#######################################

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
#add_service_files(
#  FILES
#)

## Generate added messages and services with any dependencies listed here
#generate_messages(
#  DEPENDENCIES
#  std_msgs
#)

###################################################
## Declare things to be passed to other projects ##
###################################################

## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
   INCLUDE_DIRS include
   LIBRARIES sbp_device swiftnav_ros_driver
   CATKIN_DEPENDS diagnostic_updater roscpp sensor_msgs std_srvs
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  matlab
)

## Declare a cpp library
add_library(sbp_device
  src/sbp_device.c
)

add_library(swiftnav_ros_driver
  src/swiftnav_ros_driver.cpp
  src/imu_handler.cpp
)

add_library(swiftnav_ros_orientation_driver
  src/orientation/swiftnav_ros_orientation_driver.cpp
)

add_subdirectory(matlab)

add_library(three_antenna_gps_lib
 src/gps_three_antenna.cpp)
 target_link_libraries(three_antenna_gps_lib ${catkin_LIBRARIES} gps_jaclib_interface_3d)

## Declare a cpp executable
add_executable(swiftnav_ros_node src/swiftnav_ros_node.cpp)
add_executable(swiftnav_ros_test src/sbp_device.c)
add_executable(swiftnav_ros_orientation_node src/orientation/swiftnav_ros_orientation_node.cpp)

add_executable(three_antenna_gps_node src/gps_three_antenna_node.cpp)
target_link_libraries(three_antenna_gps_node ${catkin_LIBRARIES} three_antenna_gps_lib)

add_executable(two_antenna_gps_node src/gps_two_antenna.cpp)
add_executable(two_antenna_gps_average_node src/gps_two_antenna_average.cpp)

catkin_add_gtest(test_two_gps_antenna test/test_two_gps_antenna.cpp)
target_link_libraries(test_two_gps_antenna     
  ${GTEST_LIBRARIES} Threads::Threads 
)
add_dependencies(test_two_gps_antenna ${catkin_EXPORTED_TARGETS})

catkin_add_gtest(test_twod_three_gps_antenna test/test_twod_three_gps_antenna.cpp)
target_link_libraries(test_twod_three_gps_antenna     
  ${GTEST_LIBRARIES} Threads::Threads 
)
add_dependencies(test_twod_three_gps_antenna ${catkin_EXPORTED_TARGETS})

target_link_libraries(two_antenna_gps_node ${catkin_LIBRARIES} gps_jaclib_interface_2d)
target_link_libraries(two_antenna_gps_average_node ${catkin_LIBRARIES} gps_jaclib_interface_2d)

## Add dependencies to the executable
# add_dependencies(yei_swiftnav_ros_node ${PROJECT_NAME})

## Specify libraries to link a library or executable target against
target_link_libraries(sbp_device
  ${SBP}
)
target_link_libraries(swiftnav_ros_test
  ${SBP}
)
target_link_libraries(swiftnav_ros_driver
  sbp
  sbp_device
)
add_dependencies(swiftnav_ros_driver ${catkin_EXPORTED_TARGETS})

target_link_libraries(swiftnav_ros_orientation_driver
  sbp
  sbp_device
)
add_dependencies(swiftnav_ros_orientation_driver ${catkin_EXPORTED_TARGETS})

target_link_libraries(swiftnav_ros_node
  swiftnav_ros_driver
  ${catkin_LIBRARIES}
)

target_link_libraries(swiftnav_ros_orientation_node
  swiftnav_ros_orientation_driver
  ${catkin_LIBRARIES}
)

#############
## Install ##
#############

## Mark executable scripts (Python etc.) for installation
## not required for python when using catkin_python_setup()
# install(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables and/or libraries for installation
install(TARGETS sbp_device swiftnav_ros_driver swiftnav_ros_node swiftnav_ros_test
# ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
  PATTERN ".svn" EXCLUDE
)

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_yei_swiftnav_ros.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)

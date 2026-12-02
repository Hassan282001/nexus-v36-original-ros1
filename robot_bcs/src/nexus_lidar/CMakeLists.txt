cmake_minimum_required(VERSION 3.0.2)
project(nexus_lidar)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  actionlib
  actionlib_msgs
  nexus_pause_control
  nexus_action_service_definition
  ddynamic_reconfigure
  )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES nexus_lidar
#  CATKIN_DEPENDS roscpp std_msgs
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

add_executable(lidar_node
    include/nexus_lidar/LidarPauser.hpp
    src/LidarPauser/LidarPauser.cpp
    src/LidarPauser/main.cpp
)

target_compile_features(lidar_node PRIVATE cxx_std_17)
target_link_libraries(lidar_node ${catkin_LIBRARIES})
target_include_directories(lidar_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/nexus_lidar)
add_dependencies(lidar_node ${catkin_EXPORTED_TARGETS})

add_executable(plc_lidar_node
    
    include/nexus_lidar/PLCLidarPauser.hpp
    src/PLCLidarPauser/PLCLidarPauser.cpp
    src/PLCLidarPauser/main.cpp
)

target_compile_features(plc_lidar_node PRIVATE cxx_std_17)
target_link_libraries(plc_lidar_node ${catkin_LIBRARIES})
target_include_directories(plc_lidar_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/nexus_lidar)
add_dependencies(plc_lidar_node ${catkin_EXPORTED_TARGETS})

#############
## Install ##
#############

install(TARGETS lidar_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

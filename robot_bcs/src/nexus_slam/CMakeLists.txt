cmake_minimum_required(VERSION 3.0.2)
project(nexus_slam)

## Compile as C++11, supported in ROS Kinetic and newer
#add_compile_options(-std=c++11)

set(CMAKE_CXX_STANDARD 17)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED 
  tf 
  nav_msgs 
  visualization_msgs  
  message_runtime 
  message_generation  
  geometry_msgs
  ddynamic_reconfigure
  nexus_tf_broadcaster
  nexus_action_service_definition
  rosbag
  message_filters
  image_transport
  cv_bridge
  nexus_utility
  nexus_delta_setter
)

find_package(MRPT 2.10 REQUIRED COMPONENTS poses slam math)


## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS systemp)
find_package(Boost REQUIRED COMPONENTS thread system)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

find_package(modern_robotics REQUIRED)

add_message_files(
   FILES
   slam_time_profile.msg
#   Message2.msg
 )

## Generate added messages and services with any dependencies listed here
 generate_messages(
   DEPENDENCIES
   std_msgs  # Or other packages containing msgs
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
#  LIBRARIES pf_slam
#  CATKIN_DEPENDS message_runtime
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
 include
 ${catkin_INCLUDE_DIRS}
)

# Declare a C++ library
#add_library(${PROJECT_NAME}
#   src/fastslam.cpp
#   src/tools.cpp
#)

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} #${catkin_EXPORTED_TARGETS})
#include_directories ( ${MRPT_INCLUDE_DIRS} )

add_library(slam_lib
  src/association_mrpt_interface.cpp
  src/camera.cpp 
  src/fastslam_1.cpp
  src/fastslam_base.cpp
  src/fastslam_functions.cpp
  src/jacobian.cpp
  src/jacobian_2D.cpp
  src/negative_information.cpp
  src/particle.cpp
  src/slam_base.cpp
  src/visualize.cpp
  src/math_functions.cpp
  src/matrix_manipulation.cpp
  src/dynamic_reconfigure.cpp
    include/cmatrix_dynamic_extensions.h src/cmatrix_dynamic_extensions.cpp)

find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

add_dependencies(slam_lib ${catkin_EXPORTED_TARGETS})
target_link_libraries(slam_lib modern_robotics ${catkin_LIBRARIES} ${Boost_LIBRARIES} ${MRPT_LIBRARIES} ${eigen_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(slam_lib ${catkin_EXPORTED_TARGETS})

add_executable(slam_node src/slam_node.cpp)
target_link_libraries(slam_node slam_lib)
add_dependencies(slam_node ${catkin_EXPORTED_TARGETS})

file(GLOB CATKIN_GTESTS
	"test/*.cpp"
)

foreach(CATKIN_GTEST ${CATKIN_GTESTS})

  get_filename_component(TARGET_NAME ${CATKIN_GTEST} NAME_WE)
  catkin_add_gtest(${TARGET_NAME} ${CATKIN_GTEST})
  target_link_libraries(${TARGET_NAME}     
    slam_lib ${catkin_LIBRARIES} ${GTEST_LIBRARIES} Threads::Threads
  )
  add_dependencies(${TARGET_NAME} ${catkin_EXPORTED_TARGETS})

endforeach(CATKIN_GTEST ${CATKIN_GTESTS})

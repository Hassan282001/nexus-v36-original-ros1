cmake_minimum_required(VERSION 3.0.2)
project(nexus_utility)

## Compile as C++11, supported in ROS Kinetic and newer

set(CMAKE_CXX_STANDARD 17)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  message_filters
  nav_msgs
  roscpp
  nexus_msgs
  nexus_action_service_definition
  image_transport
  message_generation
  message_runtime
  actionlib
  actionlib_msgs
  tf
)

find_package(modern_robotics REQUIRED)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
 #add_action_files(
#   FILES
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   std_msgs
   actionlib
   actionlib_msgs
   
 )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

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
  INCLUDE_DIRS include
  LIBRARIES nexus_utility
#  CATKIN_DEPENDS message_filters nav_msgs roscpp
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

add_library(nexus_utility
  src/algebra_helper.cpp
  src/linear_algebra_utility_functions.cpp
  src/random_utility.cpp
  )

## Declare a C++ library
add_library(priority_selector_lib
   src/priority_selector.cpp   
)

target_link_libraries(priority_selector_lib
${catkin_LIBRARIES}
)

add_library(detections_sync_lib
  src/detections_sync.cpp)
target_link_libraries(detections_sync_lib
${catkin_LIBRARIES} priority_selector_lib modern_robotics
)

add_executable(detections_sync_node src/detections_sync_node.cpp)
add_dependencies(detections_sync_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(detections_sync_node detections_sync_lib)

add_library(weed_isolator_lib src/weed_isolator.cpp)
add_dependencies(weed_isolator_lib ${catkin_EXPORTED_TARGETS})
target_link_libraries(weed_isolator_lib ${catkin_LIBRARIES})

add_executable(weed_isolator_node src/weed_isolator_node.cpp)
add_dependencies(weed_isolator_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(weed_isolator_node ${catkin_LIBRARIES} weed_isolator_lib)

catkin_add_gtest(test_weed_isolator test/test_weed_isolator.cpp)
target_link_libraries(test_weed_isolator     
  ${GTEST_LIBRARIES} weed_isolator_lib
)
add_dependencies(test_weed_isolator ${catkin_EXPORTED_TARGETS})


catkin_add_gtest(test_filter_nan_negative test/test_filter_nan_negative.cpp)
target_link_libraries(test_filter_nan_negative     
  ${GTEST_LIBRARIES} detections_sync_lib
)
add_dependencies(test_filter_nan_negative ${catkin_EXPORTED_TARGETS})

catkin_add_gtest(test_collision_class test/test_collision_class.cpp)
target_link_libraries(test_collision_class     
  ${GTEST_LIBRARIES}
  nexus_utility
  ${catkin_LIBRARIES}
)
add_dependencies(test_collision_class ${catkin_EXPORTED_TARGETS})

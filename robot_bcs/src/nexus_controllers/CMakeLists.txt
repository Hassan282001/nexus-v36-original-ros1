cmake_minimum_required(VERSION 3.0.2)
project(nexus_controllers)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf
  actionlib
  actionlib_msgs
  message_filters
  nexus_tf_broadcaster
  nexus_msgs
  nexus_action_service_definition
  nexus_codian_manager
  nexus_pause_control
  nexus_trajectory
  nexus_types
  nexus_collision_check
  nexus_utility
  nexus_gripper_optimization
  message_generation
  message_runtime
  cv_bridge
  rosbag
  image_transport
  ddynamic_reconfigure
)
find_package(OpenMP)

find_package(OpenCV REQUIRED)
if(OpenCV_FOUND)
  message("OpenCV Libs: ${OpenCV_LIBS}")
  message("OpenCV Headers: ${OpenCV_INCLUDE_DIRS}\n")
else()
  message(FATAL_ERROR "OpenCV NOT FOUND\n")
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(modern_robotics REQUIRED)

find_package(Eigen3 QUIET)
if(NOT EIGEN3_FOUND)
  find_package(cmake_modules REQUIRED)
  find_package(Eigen REQUIRED)
  set(EIGEN3_INCLUDE_DIRS ${EIGEN_INCLUDE_DIRS})
endif()

# Note that eigen 3.2 (on Ubuntu Wily) only provides EIGEN3_INCLUDE_DIR,
# not EIGEN3_INCLUDE_DIRS, so we have to set the latter from the former.
if(NOT EIGEN3_INCLUDE_DIRS)
  set(EIGEN3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
endif()



## System dependencies are found with CMake's conventions
find_package(Boost REQUIRED COMPONENTS system filesystem serialization)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
catkin_python_setup()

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
#   intArray.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
add_service_files(
  FILES
  userPassIdle.srv
  SetThinningParameters.srv
)

## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   actionlib_msgs
   std_msgs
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
generate_dynamic_reconfigure_options(
  cfg/Thinner.cfg
#   cfg/DynReconf2.cfg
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
    LIBRARIES base_controller
#  CATKIN_DEPENDS nexus_can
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
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIR}
  )


file(GLOB TARGET_PROJECTION_FILES
	"src/target_projection/*.cpp"
)

message(STATUS "TARGET_PROJECTION_FILES: ${TARGET_PROJECTION_FILES}")

add_library(target_projection_lib ${TARGET_PROJECTION_FILES})
target_link_libraries(target_projection_lib ${catkin_LIBRARIES} modern_robotics)
add_dependencies(target_projection_lib ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


file(GLOB BASE_CONTROLLER_FILES
	"src/base_controller/*.cpp"
)

message(STATUS "BASE_CONTROLLER_FILES: ${BASE_CONTROLLER_FILES}")

add_library(base_controller ${BASE_CONTROLLER_FILES})
target_link_libraries(base_controller ${catkin_LIBRARIES} modern_robotics ${OpenCV_LIBRARIES} action_service_utility_lib action_service_get_trajectory_lib ${Boost_LIBRARIES} nexus_gripper_optimization_lib target_projection_lib)
add_dependencies(base_controller ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

file(GLOB SOURCE_FILES
	"src/*.cpp"
)
  

add_executable(test_nn run/test_nn.cpp)
target_link_libraries(test_nn ${catkin_LIBRARIES})
add_dependencies(test_nn ${catkin_EXPORTED_TARGETS})

add_executable(onestep_controller_node 
  node/onestep_controller_node.cpp
  src/controllers/onestep_controller.cpp
)
target_link_libraries(onestep_controller_node base_controller)
add_dependencies(onestep_controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(weed_assigner_lib src/weed_assigner.cpp src/vertical_pad_setter.cpp)
target_link_libraries(weed_assigner_lib ${catkin_LIBRARIES} target_projection_lib)

find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

file(GLOB CATKIN_GTESTS
	"test/*.cpp"
)

foreach(CATKIN_GTEST ${CATKIN_GTESTS})

  get_filename_component(TARGET_NAME ${CATKIN_GTEST} NAME_WE)
  catkin_add_gtest(${TARGET_NAME} ${CATKIN_GTEST})
  target_link_libraries(${TARGET_NAME}     
    ${GTEST_LIBRARIES} Threads::Threads base_controller weed_assigner_lib
  )
  add_dependencies(${TARGET_NAME} ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)

endforeach(CATKIN_GTEST ${CATKIN_GTESTS})

add_executable(weed_assigner_node node/weed_assigner_node.cpp)
target_link_libraries(weed_assigner_node ${catkin_LIBRARIES} weed_assigner_lib)
add_dependencies(weed_assigner_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(dummy_interface_node node/dummy_interface.cpp)
target_link_libraries(dummy_interface_node ${catkin_LIBRARIES})
add_dependencies(dummy_interface_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(working_area_visualizer_node node/working_area_visualizer_node.cpp)
target_link_libraries(working_area_visualizer_node ${catkin_LIBRARIES})
add_dependencies(working_area_visualizer_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(run_reproject run/run_reproject.cpp)
target_link_libraries(run_reproject ${catkin_LIBRARIES})
add_dependencies(run_reproject ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(run_parabolic_offsets run/run_parabolic_offsets.cpp)
target_link_libraries(run_parabolic_offsets ${catkin_LIBRARIES})
add_dependencies(run_parabolic_offsets ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(run_grid_search run/run_grid_search.cpp)
target_link_libraries(run_grid_search ${catkin_LIBRARIES} base_controller)
add_dependencies(run_grid_search ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(generate_landmark_bag src/generate_landmark_bag.cpp)
target_link_libraries(generate_landmark_bag ${catkin_LIBRARIES})
add_dependencies(generate_landmark_bag ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(analyze_durations run/analyze_durations.cpp)
target_link_libraries(analyze_durations base_controller OpenMP::OpenMP_CXX)
add_dependencies(analyze_durations ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(sample_errors run/sample_errors.cpp)
target_link_libraries(sample_errors base_controller OpenMP::OpenMP_CXX)
add_dependencies(sample_errors ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})



cmake_minimum_required(VERSION 2.8.3)
project(nexus_waypoint_follow)

## Compile as C++17, supported in ROS Kinetic and newer
add_compile_options(-std=c++17)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED 
  roscpp
	message_runtime 
	message_generation 
	ddynamic_reconfigure
  dynamic_reconfigure 
	std_msgs 
	nav_msgs 
	twist_mux 
	actionlib
  actionlib_msgs
  geometry_msgs
  visualization_msgs
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html

catkin_python_setup()

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  DashboardData.msg
  FeedbackData.msg
  Segment.msg
)

## Generate services in the 'srv' folder
add_service_files(
  FILES
  pause.srv
  offset_value.srv
)

## Generate actions in the 'action' folder
add_action_files(
  DIRECTORY action
  FILES
  navigation_task.action
)

## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   actionlib_msgs
   std_msgs  # Or other packages containing msgs
   nav_msgs
   geometry_msgs
   visualization_msgs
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
  CATKIN_DEPENDS 
)

###########
## Build ##
###########
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
add_library(${PROJECT_NAME}_lib
  src/geometry.cpp
  src/Services/roll_adjustator.cpp
  src/Controller/navigation_controller.cpp
  src/Services/position_service.cpp
  src/Services/pid_service.cpp
  src/Services/navigation_tools.cpp
  src/Services/map_service.cpp
  src/Services/gradient_service.cpp
  src/StateMachine/state_node.cpp
  src/StateMachine/navigation_blackboard.cpp
  src/Services/speed_service.cpp
  src/Services/visualization_service.cpp
  src/Services/safety_zone_service.cpp
)
add_dependencies(${PROJECT_NAME}_lib ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)
target_link_libraries(${PROJECT_NAME}_lib ${catkin_LIBRARIES})


add_executable(
  nexus_navigation_web_client_node
  src/uwui/echo_client.cpp
  src/uwui/ui_client.cpp
  src/uwui/ui_feedback.cpp
)
add_dependencies(nexus_navigation_web_client_node ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)
target_link_libraries(nexus_navigation_web_client_node ${catkin_LIBRARIES})

add_executable(
  ${PROJECT_NAME}_node
  src/waypoint_follow_server.cpp
  src/geometry.cpp
  src/Services/roll_adjustator.cpp
  src/Controller/navigation_controller.cpp
  src/Services/position_service.cpp
  src/Services/pid_service.cpp
  src/Services/navigation_tools.cpp
  src/Services/map_service.cpp
  src/Services/gradient_service.cpp
  src/StateMachine/state_node.cpp
  src/StateMachine/navigation_blackboard.cpp
  src/Services/speed_service.cpp
  src/Services/visualization_service.cpp
  src/Services/safety_zone_service.cpp
)
add_dependencies(${PROJECT_NAME}_node ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)
target_link_libraries(${PROJECT_NAME}_node ${catkin_LIBRARIES})


  
## Add folders to be run by python nosetests
if(CATKIN_ENABLE_TESTING)
  # find_package(nexus_waypoint_follow)
  find_package(
    rostest REQUIRED
    message_runtime 
    message_generation 
    std_msgs 
    nav_msgs
    geometry_msgs
    visualization_msgs
    dynamic_reconfigure
  )
  #add_rostest(test/test_integration_path_manager.test DEPENDENCIES ${${PROJECT_NAME}_EXPORTED_TARGETS})
  #add_rostest(test/test_integration_polygon_manager.test DEPENDENCIES ${${PROJECT_NAME}_EXPORTED_TARGETS})
endif()

find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

file(GLOB CATKIN_GTESTS
	"test/*.cpp"
)

foreach(CATKIN_GTEST ${CATKIN_GTESTS})

  get_filename_component(TARGET_NAME ${CATKIN_GTEST} NAME_WE)
  catkin_add_gtest(${TARGET_NAME} ${CATKIN_GTEST})
  target_link_libraries(${TARGET_NAME}     
    ${PROJECT_NAME}_lib ${catkin_LIBRARIES} ${GTEST_LIBRARIES}
  )
  add_dependencies(${TARGET_NAME} ${catkin_EXPORTED_TARGETS})

endforeach(CATKIN_GTEST ${CATKIN_GTESTS})

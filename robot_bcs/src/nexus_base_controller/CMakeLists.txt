cmake_minimum_required(VERSION 3.0.2)
project(nexus_base_controller)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)
set(CMAKE_CXX_STANDARD 17)
## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
    std_msgs
    message_generation
    message_runtime
    tf
    nexus_action_service_definition
  ddynamic_reconfigure
)

add_service_files(
  FILES
  toggleBroadcast.srv
)

add_message_files(
  FILES
  inPhaseCommand.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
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
#  LIBRARIES nexus_base_controller
#  CATKIN_DEPENDS other_catkin_pkg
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


add_library(base_controller_real
   src/base_controller_real.cpp
   src/kinematic_base.cpp
   src/make_psd.cpp
   src/normalize_angle.cpp
   src/derivative.cpp
   src/base_controller_outphase.cpp
   src/base_controller_inphase.cpp
   src/jacobian/odometry_jacobian.cpp
)
target_link_libraries(base_controller_real     
  ${catkin_LIBRARIES}
)
add_dependencies(base_controller_real ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)

add_executable(${PROJECT_NAME}_node node/base_controller_node_real.cpp)
target_link_libraries(${PROJECT_NAME}_node     
base_controller_real
)

add_library(base_controller_sim
   src/base_controller_sim.cpp
   src/kinematic_base.cpp
   src/make_psd.cpp
   src/normalize_angle.cpp
   src/derivative.cpp
   src/base_controller_outphase.cpp
   src/jacobian/odometry_jacobian.cpp
)
target_link_libraries(base_controller_sim     
  ${catkin_LIBRARIES}
)
add_dependencies(base_controller_sim ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)

add_executable(${PROJECT_NAME}_node_sim node/base_controller_node_sim.cpp)
target_link_libraries(${PROJECT_NAME}_node_sim     
base_controller_sim
)

file(GLOB CATKIN_GTESTS
	"test/*.cpp"
)

foreach(CATKIN_GTEST ${CATKIN_GTESTS})

  get_filename_component(TARGET_NAME ${CATKIN_GTEST} NAME_WE)
  catkin_add_gtest(${TARGET_NAME} ${CATKIN_GTEST})
  target_link_libraries(${TARGET_NAME}     
    ${GTEST_LIBRARIES} Threads::Threads base_controller_real
  )
  add_dependencies(${TARGET_NAME} ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencpp)

endforeach(CATKIN_GTEST ${CATKIN_GTESTS})

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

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
# catkin_add_gtest(${PROJECT_NAME}-test test/test_nexus_base_controller.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)

cmake_minimum_required(VERSION 3.0.2)
project(nexus_gripper_optimization)
set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    message_generation
    message_runtime
    nexus_action_service_definition
    nexus_types
)
generate_messages(
   DEPENDENCIES
   std_msgs  # Or other packages containing msgs
 )

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES nexus_gripper_optimization_lib
#  CATKIN_DEPENDS nexus_action_service_definition rospy
#  DEPENDS system_lib
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)


add_library(
    ${PROJECT_NAME}_lib
    src/pso.cpp
    src/gripper_optimization.cpp
)

add_dependencies(
  ${PROJECT_NAME}_lib 
  ${catkin_EXPORTED_TARGETS} 
  ${PROJECT_NAME}_gencpp
)

add_executable(nexus_gripper_optimization_node
  src/gripper_optimization_node.cpp
)

target_link_libraries(nexus_gripper_optimization_node ${PROJECT_NAME}_lib ${catkin_LIBRARIES})
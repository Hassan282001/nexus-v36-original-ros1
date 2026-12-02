cmake_minimum_required(VERSION 3.0.2)
project(nexus_robot_localization)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED robot_localization message_filters roscpp)

# find_package(Boost REQUIRED COMPONENTS system)
# catkin_python_setup()

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES nexus_robot_localization
#  CATKIN_DEPENDS other_catkin_pkg
#  DEPENDS system_lib
)

include_directories(
# include
${catkin_INCLUDE_DIRS}
)

add_executable(synchronize_imu src/synchronize_imu.cpp)
target_link_libraries(synchronize_imu ${catkin_LIBRARIES})

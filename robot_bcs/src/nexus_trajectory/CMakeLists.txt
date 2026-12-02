cmake_minimum_required(VERSION 3.0.2)
project(nexus_trajectory)

### ROS ###
find_package(catkin REQUIRED COMPONENTS
	roscpp
  std_msgs
  tf2_ros
  nexus_action_service_definition
  # message_generation
  nexus_types
  nexus_collision_check
  nexus_codian_manager
  nexus_tf_broadcaster
  tf
  nexus_utility
)

set(CMAKE_CXX_STANDARD 17)

find_package(Threads REQUIRED)

find_package(modern_robotics REQUIRED)
find_package(Eigen3 QUIET)

if(NOT EIGEN3_FOUND)
  find_package(cmake_modules REQUIRED)
  find_package(Eigen REQUIRED)
  set(EIGEN3_INCLUDE_DIRS ${EIGEN_INCLUDE_DIRS})
endif()

if(NOT EIGEN3_INCLUDE_DIRS)
  set(EIGEN3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})
endif()

include_directories(${EIGEN3_INCLUDE_DIRS})

include_directories(${catkin_INCLUDE_DIRS})
include_directories(include)
include_directories(cubicspline/include)
include_directories(linspace/include)
include_directories(encoder/include)
include_directories(optimal_trajectory/include)

add_library(cubicspline_lib
    cubicspline/splines.cpp
)

add_library(linspace_lib
    linspace/linspace.cpp
)

add_library(encoder_lib
    encoder/enDat21_encoder.cpp
    encoder/conversion_helper.cpp
)

add_library(current_convertion_lib
  current/current_convertion.cpp
)

add_library(optimal_trajectory_lib
  optimal_trajectory/optimal_trajectory.cpp
  optimal_trajectory/path.cpp
)
target_link_libraries(optimal_trajectory_lib ${EIGEN_LIBRARIES})

add_library(trajectory_interface 
trajectory/trajectory_interface.cpp
trajectory/trajectory_space_functions.cpp
trajectory/trajectory_twist_prediction_functions.cpp
trajectory/trajectory_rad_to_count_function.cpp
trajectory/trajectory_spline_functions.cpp
trajectory/trajectory_delta_functions.cpp
trajectory/trajectory_prepare_for_pvt.cpp
trajectory/trajectory_point_to_point_functions.cpp
trajectory/trajectory_optimal_functions.cpp
trajectory/trajectory_stitch.cpp
trajectory/trajectory_twist_impose_functions.cpp
trajectory/control_points.cpp

)

target_link_libraries(trajectory_interface cubicspline_lib linspace_lib encoder_lib optimal_trajectory_lib ${catkin_LIBRARIES} ${EIGEN_LIBRARIES} modern_robotics)

add_dependencies(trajectory_interface ${catkin_EXPORTED_TARGETS})

catkin_package(
  INCLUDE_DIRS include cubicspline/include linspace/include encoder/include optimal_trajectory/include current
  LIBRARIES trajectory_interface cubicspline_lib linspace_lib encoder_lib optimal_trajectory_lib current_convertion_lib
  CATKIN_DEPENDS 
  DEPENDS 
)


add_executable(run_gripper_trajectory run/run_gripper_trajectory.cpp)
target_link_libraries(run_gripper_trajectory trajectory_interface)

add_executable(run_spline run/run_spline.cpp)
target_link_libraries(run_spline ${GTEST_LIBRARIES} trajectory_interface)
add_dependencies(run_spline ${catkin_EXPORTED_TARGETS})

add_executable(run_spline_single run/run_spline_single.cpp)
target_link_libraries(run_spline_single ${GTEST_LIBRARIES} trajectory_interface)
add_dependencies(run_spline_single ${catkin_EXPORTED_TARGETS})

add_executable(run_stitch run/run_stitch.cpp)
target_link_libraries(run_stitch ${GTEST_LIBRARIES} trajectory_interface)
add_dependencies(run_stitch ${catkin_EXPORTED_TARGETS})

add_executable(run_impose_twist_constant run/run_impose_twist_constant.cpp)
target_link_libraries(run_impose_twist_constant ${GTEST_LIBRARIES} trajectory_interface)
add_dependencies(run_impose_twist_constant ${catkin_EXPORTED_TARGETS})

add_executable(run_straight run/run_straight.cpp)
target_link_libraries(run_straight ${GTEST_LIBRARIES} trajectory_interface)
add_dependencies(run_straight ${catkin_EXPORTED_TARGETS})

find_package(GTest REQUIRED)
include_directories(${GTEST_INCLUDE_DIRS})

catkin_add_gtest(test_collision_checker test/collision_avoidance_test.cpp)
target_link_libraries(test_collision_checker ${GTEST_LIBRARIES} trajectory_interface)

catkin_add_gtest(test_encoder test/encoder_test.cpp)
target_link_libraries(test_encoder ${GTEST_LIBRARIES} trajectory_interface)

install(TARGETS trajectory_interface
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION bin
)

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/include
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/cubicspline/include
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/linspace/include
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/encoder/include
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

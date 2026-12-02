cmake_minimum_required (VERSION 2.8.11)
project (GPS_JACOBIANS)

# Create a library called "Hello" which includes the source file "hello.cxx".
# The extension is already found. Any number of sources could be listed here.
include_directories(common)
find_package(catkin REQUIRED COMPONENTS roscpp)

include_directories(include
  ${catkin_INCLUDE_DIRS}
)

add_library(gps_jaclib_common
common/sign.cpp
common/rt_powd_snf.cpp
common/b_sqrt.cpp
common/rt_atan2d_snf.cpp
)

add_library (gps_jaclib_3d
jacobian_3d/jacobian.cpp
) 
target_link_libraries(gps_jaclib_3d gps_jaclib_common)
target_include_directories(gps_jaclib_3d PUBLIC common)

add_library (gps_jaclib_interface_3d
    interface_3d.cpp
)
target_link_libraries(gps_jaclib_interface_3d gps_jaclib_3d)

add_library(gps_jaclib_2d
jacobian_2d/jacobian_x.cpp
jacobian_2d/jacobian_y.cpp
jacobian_2d/jacobian_yaw.cpp
)
target_link_libraries(gps_jaclib_2d gps_jaclib_common)
target_include_directories(gps_jaclib_2d PUBLIC common)

add_library (gps_jaclib_interface_2d
    interface_2d.cpp
)
target_link_libraries(gps_jaclib_interface_2d gps_jaclib_2d)

catkin_add_gtest(test_spsd test/test_spsd.cpp)
target_link_libraries(test_spsd gps_jaclib_interface_2d gps_jaclib_interface_3d ${GTEST_LIBRARIES} Threads::Threads ${catkin_LIBRARIES})

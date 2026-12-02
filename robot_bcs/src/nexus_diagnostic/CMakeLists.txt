cmake_minimum_required(VERSION 3.0.2)
project(nexus_diagnostic)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED
    message_runtime 
    message_generation
    std_msgs 
    dynamic_reconfigure
    COMPONENTS
)

catkin_python_setup()

generate_messages(
   DEPENDENCIES
   std_msgs  # Or other packages containing msgs
)

catkin_package(
    INCLUDE_DIRS
    CATKIN_DEPENDS message_runtime
)



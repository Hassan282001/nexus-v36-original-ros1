cmake_minimum_required (VERSION 2.8.11)
project (nexus_state_machine)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
	roscpp
     actionlib
     actionlib_msgs
     nexus_can
     nexus_action_service_definition
     nexus_delta_setter
)

find_package (Threads REQUIRED)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES 
#  CATKIN_DEPENDS 
#  DEPENDS 
)

file(GLOB statemachine_src
     "statemachine/*.h"
     "statemachine/*.cpp"
)

include_directories(statemachine)
include_directories(modbusinterface)
include_directories(classerror)

include_directories(PLC)
include_directories(rosinterface)
include_directories(${catkin_INCLUDE_DIRS})

add_library (statemachine_lib ${statemachine_src})

file(GLOB modbusinterface_src
     "modbusinterface/*.h"
     "modbusinterface/*.cpp"
)

add_library ( modbusinterface_lib ${modbusinterface_src})
target_link_libraries(modbusinterface_lib modbus)

file(GLOB classerorr_src
     "classerror/*.h"
     "classerror/*.cpp"
)

add_library ( classerror_lib ${classerorr_src})
target_link_libraries(classerror_lib modbusinterface_lib ${catkin_LIBRARIES})

file(GLOB rosinterface_src
     "rosinterface/*.h"
     "rosinterface/*.cpp"
)

add_library ( rosinterface_lib ${rosinterface_src})
target_link_libraries(rosinterface_lib ${catkin_LIBRARIES})
add_dependencies(rosinterface_lib ${catkin_EXPORTED_TARGETS})

file(GLOB PLC_src
     "PLC/*.h"
     "PLC/*.cpp"
)


add_library ( plc_lib ${PLC_src})
target_link_libraries(plc_lib modbusinterface_lib statemachine_lib ${CMAKE_THREAD_LIBS_INIT} rosinterface_lib classerror_lib ${catkin_LIBRARIES})
add_dependencies(plc_lib ${catkin_EXPORTED_TARGETS})

add_executable(main src/main.cpp)
target_link_libraries(main plc_lib)

add_executable(toggle_register src/toggle_register.cpp)
target_link_libraries(toggle_register ${catkin_LIBRARIES})

#add_executable(write_to_register write_to_register.cpp)
#target_link_libraries(write_to_register plc_lib)


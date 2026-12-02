cmake_minimum_required(VERSION 2.8)

message(STATUS "Configuring application")

include_directories(include ${Boost_INCLUDE_DIRS} ${catkin_INCLUDE_DIRS})

# Find all source files in the src directory
file(GLOB_RECURSE TARGETS_SRC "src/*.cpp")
# Find all header files in the include directory
#file(GLOB_RECURSE HEADERS "include/*.h")

# Create library
set(LIB_TARGET_NAME kacanopen_application)
add_library(${LIB_TARGET_NAME} SHARED ${TARGETS_SRC})
#target_sources(${LIB_TARGET_NAME} PRIVATE ${HEADERS})

add_dependencies(${LIB_TARGET_NAME} nexus_can_gencfg)
add_dependencies(${LIB_TARGET_NAME} ${catkin_EXPORTED_TARGETS})
set_property(TARGET ${LIB_TARGET_NAME} PROPERTY CXX_STANDARD 17)

# Boost filesystem required! See ../CMakeLists.txt
target_link_libraries(${LIB_TARGET_NAME} ${Boost_SYSTEM_LIBRARY} ${Boost_FILESYSTEM_LIBRARY} ${CMAKE_THREAD_LIBS_INIT} kacanopen_core kacanopen_master ${catkin_LIBRARIES})
add_dependencies(${LIB_TARGET_NAME} ${catkin_EXPORTED_TARGETS})

file(GLOB NODE_TARGETS_SRC
	"node/*.cpp"
	"run/*cpp"
)

foreach(NODE_TARGET_SRC ${NODE_TARGETS_SRC})

	get_filename_component(TARGET_NAME ${NODE_TARGET_SRC} NAME_WE)
	set(TARGET_NAME "kacanopen_application_${TARGET_NAME}")
	add_executable(${TARGET_NAME} ${NODE_TARGET_SRC})
	set_property(TARGET ${TARGET_NAME} PROPERTY CXX_STANDARD 17)
	target_link_libraries(${TARGET_NAME} kacanopen_core)
	target_link_libraries(${TARGET_NAME} kacanopen_master)
    target_link_libraries(${TARGET_NAME} kacanopen_application)
	add_dependencies(${TARGET_NAME} ${catkin_EXPORTED_TARGETS})

	list(APPEND KACANOPEN_APPLICATION_TARGET_NAMES ${TARGET_NAME})

endforeach(NODE_TARGET_SRC ${NODE_TARGETS_SRC})

# Install
if (${INSTALL_APPLICATIONS})
	kacanopen_install("${KACANOPEN_APPLICATION_TARGET_NAMES}" FALSE)
endif()

kacanopen_install(${LIB_TARGET_NAME} TRUE)

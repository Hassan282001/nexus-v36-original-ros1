cmake_minimum_required(VERSION 3.0.2)
project(vec_types
VERSION 1.0.0
)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
# ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} SHARED src/vec.cpp include/vec.h)

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}
  DESTINATION lib)

install(FILES
include/vec.h
DESTINATION include/${PROJECT_NAME})

# Generate and install CMake config, version and target files.
include(CMakePackageConfigHelpers)
set(CONFIG_INSTALL_DIR "lib/cmake/${PROJECT_NAME}")
set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(VERSION_CONFIG "${GENERATED_DIR}/${PROJECT_NAME}ConfigVersion.cmake")
set(PROJECT_CONFIG "${GENERATED_DIR}/${PROJECT_NAME}Config.cmake")
write_basic_package_version_file(
    "${VERSION_CONFIG}" VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion
)

configure_package_config_file(
    "cmake/Config.cmake.in"
    "${PROJECT_CONFIG}"
    INSTALL_DESTINATION "${CONFIG_INSTALL_DIR}"
)

install(FILES "${PROJECT_CONFIG}" "${VERSION_CONFIG}"
    DESTINATION "${CONFIG_INSTALL_DIR}")
install(EXPORT ${PROJECT_NAME}
  FILE ${PROJECT_NAME}Targets.cmake
  DESTINATION "${CONFIG_INSTALL_DIR}")

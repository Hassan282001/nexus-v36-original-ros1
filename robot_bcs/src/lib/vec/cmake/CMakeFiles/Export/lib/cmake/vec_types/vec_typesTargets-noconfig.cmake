#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "vec_types" for configuration ""
set_property(TARGET vec_types APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(vec_types PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libvec_types.so"
  IMPORTED_SONAME_NOCONFIG "libvec_types.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS vec_types )
list(APPEND _IMPORT_CHECK_FILES_FOR_vec_types "${_IMPORT_PREFIX}/lib/libvec_types.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

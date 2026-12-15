#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "kalman_slam::dead_reckoning_node" for configuration ""
set_property(TARGET kalman_slam::dead_reckoning_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_slam::dead_reckoning_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libdead_reckoning_node.so"
  IMPORTED_SONAME_NOCONFIG "libdead_reckoning_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_slam::dead_reckoning_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_slam::dead_reckoning_node "${_IMPORT_PREFIX}/lib/libdead_reckoning_node.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

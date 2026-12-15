#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "kalman_arch::record_video_node" for configuration ""
set_property(TARGET kalman_arch::record_video_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arch::record_video_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librecord_video_node.so"
  IMPORTED_SONAME_NOCONFIG "librecord_video_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arch::record_video_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arch::record_video_node "${_IMPORT_PREFIX}/lib/librecord_video_node.so" )

# Import target "kalman_arch::slam_serialization_node" for configuration ""
set_property(TARGET kalman_arch::slam_serialization_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arch::slam_serialization_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libslam_serialization_node.so"
  IMPORTED_SONAME_NOCONFIG "libslam_serialization_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arch::slam_serialization_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arch::slam_serialization_node "${_IMPORT_PREFIX}/lib/libslam_serialization_node.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

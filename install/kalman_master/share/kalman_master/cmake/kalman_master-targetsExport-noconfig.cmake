#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "kalman_master::arm_twist_driver_node" for configuration ""
set_property(TARGET kalman_master::arm_twist_driver_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_master::arm_twist_driver_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libarm_twist_driver_node.so"
  IMPORTED_SONAME_NOCONFIG "libarm_twist_driver_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_master::arm_twist_driver_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_master::arm_twist_driver_node "${_IMPORT_PREFIX}/lib/libarm_twist_driver_node.so" )

# Import target "kalman_master::rfid_driver_node" for configuration ""
set_property(TARGET kalman_master::rfid_driver_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_master::rfid_driver_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librfid_driver_node.so"
  IMPORTED_SONAME_NOCONFIG "librfid_driver_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_master::rfid_driver_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_master::rfid_driver_node "${_IMPORT_PREFIX}/lib/librfid_driver_node.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "kalman_arm_controller::kalman_arm_controller" for configuration ""
set_property(TARGET kalman_arm_controller::kalman_arm_controller APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arm_controller::kalman_arm_controller PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libkalman_arm_controller.so"
  IMPORTED_SONAME_NOCONFIG "libkalman_arm_controller.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arm_controller::kalman_arm_controller )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arm_controller::kalman_arm_controller "${_IMPORT_PREFIX}/lib/libkalman_arm_controller.so" )

# Import target "kalman_arm_controller::servo_publisher" for configuration ""
set_property(TARGET kalman_arm_controller::servo_publisher APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arm_controller::servo_publisher PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libservo_publisher.so"
  IMPORTED_SONAME_NOCONFIG "libservo_publisher.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arm_controller::servo_publisher )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arm_controller::servo_publisher "${_IMPORT_PREFIX}/lib/libservo_publisher.so" )

# Import target "kalman_arm_controller::extra_can" for configuration ""
set_property(TARGET kalman_arm_controller::extra_can APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arm_controller::extra_can PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libextra_can.so"
  IMPORTED_SONAME_NOCONFIG "libextra_can.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arm_controller::extra_can )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arm_controller::extra_can "${_IMPORT_PREFIX}/lib/libextra_can.so" )

# Import target "kalman_arm_controller::can_bridge" for configuration ""
set_property(TARGET kalman_arm_controller::can_bridge APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(kalman_arm_controller::can_bridge PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libcan_bridge.so"
  IMPORTED_SONAME_NOCONFIG "libcan_bridge.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS kalman_arm_controller::can_bridge )
list(APPEND _IMPORT_CHECK_FILES_FOR_kalman_arm_controller::can_bridge "${_IMPORT_PREFIX}/lib/libcan_bridge.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "unity_rs_publisher::unity_rs_publisher_node" for configuration ""
set_property(TARGET unity_rs_publisher::unity_rs_publisher_node APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(unity_rs_publisher::unity_rs_publisher_node PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libunity_rs_publisher_node.so"
  IMPORTED_SONAME_NOCONFIG "libunity_rs_publisher_node.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS unity_rs_publisher::unity_rs_publisher_node )
list(APPEND _IMPORT_CHECK_FILES_FOR_unity_rs_publisher::unity_rs_publisher_node "${_IMPORT_PREFIX}/lib/libunity_rs_publisher_node.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)

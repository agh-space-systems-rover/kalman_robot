# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target kalman_interfaces::kalman_interfaces
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${kalman_interfaces_TARGETS}.
if(kalman_interfaces_TARGETS AND NOT TARGET kalman_interfaces::kalman_interfaces)
  add_library(kalman_interfaces::kalman_interfaces INTERFACE IMPORTED)
  set_target_properties(kalman_interfaces::kalman_interfaces PROPERTIES
    INTERFACE_LINK_LIBRARIES "${kalman_interfaces_TARGETS}")
endif()

# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target unity_rs_publisher_msgs::unity_rs_publisher_msgs
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${unity_rs_publisher_msgs_TARGETS}.
if(unity_rs_publisher_msgs_TARGETS AND NOT TARGET unity_rs_publisher_msgs::unity_rs_publisher_msgs)
  add_library(unity_rs_publisher_msgs::unity_rs_publisher_msgs INTERFACE IMPORTED)
  set_target_properties(unity_rs_publisher_msgs::unity_rs_publisher_msgs PROPERTIES
    INTERFACE_LINK_LIBRARIES "${unity_rs_publisher_msgs_TARGETS}")
endif()

# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_unity_tf_static_republisher_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED unity_tf_static_republisher_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(unity_tf_static_republisher_FOUND FALSE)
  elseif(NOT unity_tf_static_republisher_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(unity_tf_static_republisher_FOUND FALSE)
  endif()
  return()
endif()
set(_unity_tf_static_republisher_CONFIG_INCLUDED TRUE)

# output package information
if(NOT unity_tf_static_republisher_FIND_QUIETLY)
  message(STATUS "Found unity_tf_static_republisher: 0.0.0 (${unity_tf_static_republisher_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'unity_tf_static_republisher' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${unity_tf_static_republisher_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(unity_tf_static_republisher_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "ament_cmake_export_targets-extras.cmake")
foreach(_extra ${_extras})
  include("${unity_tf_static_republisher_DIR}/${_extra}")
endforeach()

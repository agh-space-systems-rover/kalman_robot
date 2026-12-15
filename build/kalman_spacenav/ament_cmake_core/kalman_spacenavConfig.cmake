# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_kalman_spacenav_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED kalman_spacenav_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(kalman_spacenav_FOUND FALSE)
  elseif(NOT kalman_spacenav_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(kalman_spacenav_FOUND FALSE)
  endif()
  return()
endif()
set(_kalman_spacenav_CONFIG_INCLUDED TRUE)

# output package information
if(NOT kalman_spacenav_FIND_QUIETLY)
  message(STATUS "Found kalman_spacenav: 0.0.0 (${kalman_spacenav_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'kalman_spacenav' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${kalman_spacenav_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(kalman_spacenav_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${kalman_spacenav_DIR}/${_extra}")
endforeach()

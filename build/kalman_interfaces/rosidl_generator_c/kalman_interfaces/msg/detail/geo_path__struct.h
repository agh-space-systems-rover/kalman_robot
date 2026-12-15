// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/GeoPath.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__GEO_PATH__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__GEO_PATH__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'points'
#include "geographic_msgs/msg/detail/geo_point__struct.h"

/// Struct defined in msg/GeoPath in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__GeoPath
{
  /// lat,long vertices along a path
  geographic_msgs__msg__GeoPoint__Sequence points;
} kalman_interfaces__msg__GeoPath;

// Struct for a sequence of kalman_interfaces__msg__GeoPath.
typedef struct kalman_interfaces__msg__GeoPath__Sequence
{
  kalman_interfaces__msg__GeoPath * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__GeoPath__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__GEO_PATH__STRUCT_H_

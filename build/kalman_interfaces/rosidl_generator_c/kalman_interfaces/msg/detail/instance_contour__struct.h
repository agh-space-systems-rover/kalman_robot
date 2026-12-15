// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/InstanceContour.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'id'
// Member 'class_id'
#include "rosidl_runtime_c/string.h"
// Member 'points'
#include "kalman_interfaces/msg/detail/pixel_point__struct.h"

/// Struct defined in msg/InstanceContour in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__InstanceContour
{
  rosidl_runtime_c__String id;
  rosidl_runtime_c__String class_id;
  float score;
  kalman_interfaces__msg__PixelPoint__Sequence points;
} kalman_interfaces__msg__InstanceContour;

// Struct for a sequence of kalman_interfaces__msg__InstanceContour.
typedef struct kalman_interfaces__msg__InstanceContour__Sequence
{
  kalman_interfaces__msg__InstanceContour * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__InstanceContour__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__STRUCT_H_

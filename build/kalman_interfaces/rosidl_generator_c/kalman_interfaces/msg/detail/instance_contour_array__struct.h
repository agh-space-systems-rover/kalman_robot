// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/InstanceContourArray.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'instances'
#include "kalman_interfaces/msg/detail/instance_contour__struct.h"

/// Struct defined in msg/InstanceContourArray in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__InstanceContourArray
{
  std_msgs__msg__Header header;
  uint32_t image_width;
  uint32_t image_height;
  kalman_interfaces__msg__InstanceContour__Sequence instances;
} kalman_interfaces__msg__InstanceContourArray;

// Struct for a sequence of kalman_interfaces__msg__InstanceContourArray.
typedef struct kalman_interfaces__msg__InstanceContourArray__Sequence
{
  kalman_interfaces__msg__InstanceContourArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__InstanceContourArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_H_

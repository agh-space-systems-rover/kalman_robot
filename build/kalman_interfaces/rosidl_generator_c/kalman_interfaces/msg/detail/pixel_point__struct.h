// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/PixelPoint.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/PixelPoint in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__PixelPoint
{
  int32_t x;
  int32_t y;
} kalman_interfaces__msg__PixelPoint;

// Struct for a sequence of kalman_interfaces__msg__PixelPoint.
typedef struct kalman_interfaces__msg__PixelPoint__Sequence
{
  kalman_interfaces__msg__PixelPoint * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__PixelPoint__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__STRUCT_H_

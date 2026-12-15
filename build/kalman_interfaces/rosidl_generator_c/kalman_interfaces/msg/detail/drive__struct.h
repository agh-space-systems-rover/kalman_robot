// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/Drive.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/Drive in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__Drive
{
  /// m/s; maximum wheel speed
  float speed;
  /// 1/m; turn radius; + = left, - = right
  float inv_radius;
  /// [-1, 1]; translational wheel angle; + = left, - = right; Values outside of [-1, 1] might be interpreted as over-translation - the wheels will collectively turn over 90 degrees by arcsin(2 - abs(sin_angle)) degrees. In this case inv_radius will be smoothly reduced to zero.
  float sin_angle;
  /// rad/s; in-place rotation speed; if non-zero, other fields are ignored; + = left, - = right
  float rotation;
} kalman_interfaces__msg__Drive;

// Struct for a sequence of kalman_interfaces__msg__Drive.
typedef struct kalman_interfaces__msg__Drive__Sequence
{
  kalman_interfaces__msg__Drive * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__Drive__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_H_

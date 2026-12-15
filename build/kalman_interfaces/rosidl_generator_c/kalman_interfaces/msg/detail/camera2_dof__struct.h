// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/Camera2Dof.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/Camera2Dof in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__Camera2Dof
{
  /// selects which camera (used to resolve servo IDs on the driver side)
  uint8_t camera_id;
  /// degrees
  float yaw;
  /// degrees
  float pitch;
} kalman_interfaces__msg__Camera2Dof;

// Struct for a sequence of kalman_interfaces__msg__Camera2Dof.
typedef struct kalman_interfaces__msg__Camera2Dof__Sequence
{
  kalman_interfaces__msg__Camera2Dof * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__Camera2Dof__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_H_

// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmAxesLocks.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/ArmAxesLocks in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmAxesLocks
{
  bool x;
  bool y;
  bool z;
  bool roll;
  bool pitch;
  bool yaw;
} kalman_interfaces__msg__ArmAxesLocks;

// Struct for a sequence of kalman_interfaces__msg__ArmAxesLocks.
typedef struct kalman_interfaces__msg__ArmAxesLocks__Sequence
{
  kalman_interfaces__msg__ArmAxesLocks * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmAxesLocks__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__STRUCT_H_

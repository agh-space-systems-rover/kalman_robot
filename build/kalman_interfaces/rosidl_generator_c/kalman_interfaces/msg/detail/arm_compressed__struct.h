// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmCompressed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'joints_data'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in msg/ArmCompressed in the package kalman_interfaces.
/**
  * bit mask of joints which are sent in this command. LSB bit is joint 1, etc. If 1 then joint is sent, if 0 then joint is not sent
 */
typedef struct kalman_interfaces__msg__ArmCompressed
{
  uint8_t joints_mask;
  /// joint speed from 0 to 200 (corresponding to -1 to 1 of gamepad axis)
  rosidl_runtime_c__uint8__Sequence joints_data;
} kalman_interfaces__msg__ArmCompressed;

// Struct for a sequence of kalman_interfaces__msg__ArmCompressed.
typedef struct kalman_interfaces__msg__ArmCompressed__Sequence
{
  kalman_interfaces__msg__ArmCompressed * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmCompressed__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_H_

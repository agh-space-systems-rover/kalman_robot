// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmValues.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_H_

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

/// Struct defined in msg/ArmValues in the package kalman_interfaces.
/**
  * any kind of values for the arm
  * like angle or angular velocity
 */
typedef struct kalman_interfaces__msg__ArmValues
{
  std_msgs__msg__Header header;
  /// rad or rad/s
  float joints[6];
  /// rad or rad/s
  float jaw;
} kalman_interfaces__msg__ArmValues;

// Struct for a sequence of kalman_interfaces__msg__ArmValues.
typedef struct kalman_interfaces__msg__ArmValues__Sequence
{
  kalman_interfaces__msg__ArmValues * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmValues__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_H_

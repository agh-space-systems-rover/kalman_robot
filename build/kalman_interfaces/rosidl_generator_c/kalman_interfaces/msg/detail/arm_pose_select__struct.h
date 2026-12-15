// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmPoseSelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'RESET_4_AND_6'.
enum
{
  kalman_interfaces__msg__ArmPoseSelect__RESET_4_AND_6 = 0
};

/// Struct defined in msg/ArmPoseSelect in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmPoseSelect
{
  /// pose number to execute
  uint8_t pose_id;
} kalman_interfaces__msg__ArmPoseSelect;

// Struct for a sequence of kalman_interfaces__msg__ArmPoseSelect.
typedef struct kalman_interfaces__msg__ArmPoseSelect__Sequence
{
  kalman_interfaces__msg__ArmPoseSelect * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmPoseSelect__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_H_

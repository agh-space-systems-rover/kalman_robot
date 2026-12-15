// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmState.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'servo_status'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ArmState in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmState
{
  rosidl_runtime_c__String servo_status;
  double joint_1;
  double joint_2;
  double joint_3;
  double joint_4;
  double joint_5;
  double joint_6;
  double gripper_moving_joint;
  double collision_velocity_factor;
} kalman_interfaces__msg__ArmState;

// Struct for a sequence of kalman_interfaces__msg__ArmState.
typedef struct kalman_interfaces__msg__ArmState__Sequence
{
  kalman_interfaces__msg__ArmState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__STRUCT_H_

// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmTrajectorySelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'GOAL'.
enum
{
  kalman_interfaces__msg__ArmTrajectorySelect__GOAL = 0
};

/// Constant 'SCIENCE_GOAL'.
enum
{
  kalman_interfaces__msg__ArmTrajectorySelect__SCIENCE_GOAL = 1
};

/// Struct defined in msg/ArmTrajectorySelect in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmTrajectorySelect
{
  /// trajectory number
  uint8_t trajectory_id;
} kalman_interfaces__msg__ArmTrajectorySelect;

// Struct for a sequence of kalman_interfaces__msg__ArmTrajectorySelect.
typedef struct kalman_interfaces__msg__ArmTrajectorySelect__Sequence
{
  kalman_interfaces__msg__ArmTrajectorySelect * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmTrajectorySelect__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_H_

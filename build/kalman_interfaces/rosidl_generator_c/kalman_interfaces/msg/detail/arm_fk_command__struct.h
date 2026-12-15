// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmFkCommand.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/ArmFkCommand in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmFkCommand
{
  double gripper;
  double joint_1;
  double joint_2;
  double joint_3;
  double joint_4;
  double joint_5;
  double joint_6;
} kalman_interfaces__msg__ArmFkCommand;

// Struct for a sequence of kalman_interfaces__msg__ArmFkCommand.
typedef struct kalman_interfaces__msg__ArmFkCommand__Sequence
{
  kalman_interfaces__msg__ArmFkCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmFkCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_H_

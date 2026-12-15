// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/SupervisorMappingGoal.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'NAVIGATE_TO_PRECISE_LOCATION'.
enum
{
  kalman_interfaces__msg__SupervisorMappingGoal__NAVIGATE_TO_PRECISE_LOCATION = 0
};

/// Constant 'NAVIGATE_TO_ROUGH_LOCATION'.
enum
{
  kalman_interfaces__msg__SupervisorMappingGoal__NAVIGATE_TO_ROUGH_LOCATION = 1
};

/// Constant 'ATTEMPT_LOOP_CLOSURE'.
enum
{
  kalman_interfaces__msg__SupervisorMappingGoal__ATTEMPT_LOOP_CLOSURE = 2
};

/// Constant 'TAKE_PHOTOS'.
enum
{
  kalman_interfaces__msg__SupervisorMappingGoal__TAKE_PHOTOS = 3
};

// Include directives for member types
// Member 'location'
#include "geometry_msgs/msg/detail/point__struct.h"

/// Struct defined in msg/SupervisorMappingGoal in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__SupervisorMappingGoal
{
  uint8_t type;
  geometry_msgs__msg__Point location;
} kalman_interfaces__msg__SupervisorMappingGoal;

// Struct for a sequence of kalman_interfaces__msg__SupervisorMappingGoal.
typedef struct kalman_interfaces__msg__SupervisorMappingGoal__Sequence
{
  kalman_interfaces__msg__SupervisorMappingGoal * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__SupervisorMappingGoal__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_H_

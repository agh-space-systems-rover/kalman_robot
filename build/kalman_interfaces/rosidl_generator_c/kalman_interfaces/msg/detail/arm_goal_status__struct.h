// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArmGoalStatus.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'SUCCESS'.
/**
  * The goal was achieved successfully.
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__SUCCESS = 0
};

/// Constant 'CANCELLING'.
/**
  * Sent cancel request to the action server, which is still processing the goal.
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__CANCELLING = 1
};

/// Constant 'CANCEL_SUCCESS'.
/**
  * The goal was successfully cancelled.
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__CANCEL_SUCCESS = 2
};

/// Constant 'CANCEL_FAILED'.
/**
  * The goal could not be cancelled
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__CANCEL_FAILED = 3
};

/// Constant 'ABORT_RECEIVED'.
/**
  * Received an abort request
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__ABORT_RECEIVED = 4
};

/// Constant 'GOAL_ACCEPTED'.
/**
  * The goal was accepted by the action server
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__GOAL_ACCEPTED = 5
};

/// Constant 'GOAL_REJECTED'.
/**
  * The goal was rejected by the action server
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__GOAL_REJECTED = 6
};

/// Constant 'FAILED'.
/**
  * Failed to achieve the goal
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__FAILED = 7
};

/// Constant 'PREEMPTING'.
/**
  * Sent preempt request because another goal was received
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__PREEMPTING = 8
};

/// Constant 'INVALID_ID'.
/**
  * The goal ID is invalid
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__INVALID_ID = 9
};

/// Constant 'EXCEPTION'.
/**
  * uint8 TOO_FAR = 10 # The start of goal is too far from the current position
  * An exception occurred
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__EXCEPTION = 11
};

/// Constant 'GOAL_SENDING'.
/**
  * The goal is being sent to the action server
 */
enum
{
  kalman_interfaces__msg__ArmGoalStatus__GOAL_SENDING = 12
};

/// Constant 'IDLE'.
enum
{
  kalman_interfaces__msg__ArmGoalStatus__IDLE = 255
};

/// Struct defined in msg/ArmGoalStatus in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArmGoalStatus
{
  /// status id
  uint8_t status;
} kalman_interfaces__msg__ArmGoalStatus;

// Struct for a sequence of kalman_interfaces__msg__ArmGoalStatus.
typedef struct kalman_interfaces__msg__ArmGoalStatus__Sequence
{
  kalman_interfaces__msg__ArmGoalStatus * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArmGoalStatus__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__STRUCT_H_

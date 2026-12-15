// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArcRscpResponse.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'ACK'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__ACK = 0l
};

/// Constant 'TASK_FINISHED'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__TASK_FINISHED = 1l
};

/// Constant 'GPS_COORDINATE'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__GPS_COORDINATE = 2l
};

/// Constant 'DISTANCE'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__DISTANCE = 3l
};

/// Constant 'MESSAGE'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__MESSAGE = 4l
};

/// Constant 'ROVER_STATUS'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__ROVER_STATUS = 5l
};

/// Constant 'ROVER_STATE_DISARMED'.
/**
  * ROVER_STATUS
  * Rover state
 */
enum
{
  kalman_interfaces__msg__ArcRscpResponse__ROVER_STATE_DISARMED = 0l
};

/// Constant 'ROVER_STATE_AUTONOMOUS'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__ROVER_STATE_AUTONOMOUS = 1l
};

/// Constant 'ROVER_STATE_MANUAL'.
enum
{
  kalman_interfaces__msg__ArcRscpResponse__ROVER_STATE_MANUAL = 2l
};

// Include directives for member types
// Member 'message'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ArcRscpResponse in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArcRscpResponse
{
  int32_t type;
  /// ACK
  /// empty
  /// TASK_FINISHED
  /// empty
  /// GPS_COORDINATE
  double latitude;
  double longitude;
  float altitude;
  /// DISTANCE
  double distance;
  /// MESSAGE
  rosidl_runtime_c__String message;
  int32_t rover_state;
  /// coordinate - reuse from GPS_COORDINATE
  double heading;
  /// battey state
  /// in volts
  float voltage;
  /// in amperes
  float current;
  /// Value between 0.0 and 1.0
  float state_of_charge;
} kalman_interfaces__msg__ArcRscpResponse;

// Struct for a sequence of kalman_interfaces__msg__ArcRscpResponse.
typedef struct kalman_interfaces__msg__ArcRscpResponse__Sequence
{
  kalman_interfaces__msg__ArcRscpResponse * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArcRscpResponse__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_H_

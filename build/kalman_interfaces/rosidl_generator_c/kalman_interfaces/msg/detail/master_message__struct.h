// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/MasterMessage.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'AUTONOMY_SWITCH'.
enum
{
  kalman_interfaces__msg__MasterMessage__AUTONOMY_SWITCH = 32
};

/// Constant 'MOTOR_SET_WHEELS'.
enum
{
  kalman_interfaces__msg__MasterMessage__MOTOR_SET_WHEELS = 64
};

/// Constant 'MOTOR_GET_TEMPERATURE'.
enum
{
  kalman_interfaces__msg__MasterMessage__MOTOR_GET_TEMPERATURE = 66
};

/// Constant 'MOTOR_SET_ESTOP'.
enum
{
  kalman_interfaces__msg__MasterMessage__MOTOR_SET_ESTOP = 67
};

/// Constant 'MOTOR_GET_ESTOP'.
enum
{
  kalman_interfaces__msg__MasterMessage__MOTOR_GET_ESTOP = 69
};

/// Constant 'MOTOR_GET_WHEELS'.
enum
{
  kalman_interfaces__msg__MasterMessage__MOTOR_GET_WHEELS = 79
};

/// Constant 'SERVO_SET'.
enum
{
  kalman_interfaces__msg__MasterMessage__SERVO_SET = 80
};

/// Constant 'SAND_STORAGE_CMD'.
/**
  * uint8 DRILL_DRILL = 0x51
 */
enum
{
  kalman_interfaces__msg__MasterMessage__SAND_STORAGE_CMD = 83
};

/// Constant 'PH_RAIL'.
/**
  * uint8 DRILL_RACK = 0x53
 */
enum
{
  kalman_interfaces__msg__MasterMessage__PH_RAIL = 83
};

/// Constant 'SCALE_REQ'.
enum
{
  kalman_interfaces__msg__MasterMessage__SCALE_REQ = 87
};

/// Constant 'PH_RES'.
enum
{
  kalman_interfaces__msg__MasterMessage__PH_RES = 92
};

/// Constant 'SCALE_RES'.
enum
{
  kalman_interfaces__msg__MasterMessage__SCALE_RES = 91
};

/// Constant 'PH_REQ'.
enum
{
  kalman_interfaces__msg__MasterMessage__PH_REQ = 89
};

/// Constant 'LASER_DIST'.
enum
{
  kalman_interfaces__msg__MasterMessage__LASER_DIST = 90
};

/// Constant 'TO_UNIVERSAL'.
enum
{
  kalman_interfaces__msg__MasterMessage__TO_UNIVERSAL = 94
};

/// Constant 'UEUOS_SET_STATE'.
enum
{
  kalman_interfaces__msg__MasterMessage__UEUOS_SET_STATE = 112
};

/// Constant 'UEUOS_SET_COLOR'.
enum
{
  kalman_interfaces__msg__MasterMessage__UEUOS_SET_COLOR = 113
};

/// Constant 'UEUOS_SET_EFFECT'.
enum
{
  kalman_interfaces__msg__MasterMessage__UEUOS_SET_EFFECT = 114
};

/// Constant 'GS_TO_PC'.
enum
{
  kalman_interfaces__msg__MasterMessage__GS_TO_PC = 128
};

/// Constant 'PC_TO_GS'.
enum
{
  kalman_interfaces__msg__MasterMessage__PC_TO_GS = 129
};

/// Constant 'GS_TO_ESP'.
enum
{
  kalman_interfaces__msg__MasterMessage__GS_TO_ESP = 132
};

/// Constant 'ESP_TO_GS'.
enum
{
  kalman_interfaces__msg__MasterMessage__ESP_TO_GS = 133
};

/// Constant 'GS_TO_ARM'.
enum
{
  kalman_interfaces__msg__MasterMessage__GS_TO_ARM = 134
};

/// Constant 'ARM_TO_GS'.
enum
{
  kalman_interfaces__msg__MasterMessage__ARM_TO_GS = 135
};

/// Constant 'FEED_SET_CAMERA'.
/**
  * No ARM_TO_PC and PC_TO_ARM because they are not needed.
 */
enum
{
  kalman_interfaces__msg__MasterMessage__FEED_SET_CAMERA = 177
};

/// Constant 'FEED_SET_CHANNEL'.
enum
{
  kalman_interfaces__msg__MasterMessage__FEED_SET_CHANNEL = 178
};

/// Constant 'FEED_SET_POWER'.
enum
{
  kalman_interfaces__msg__MasterMessage__FEED_SET_POWER = 179
};

/// Constant 'ARM_SEND_SPACEMOUSE'.
enum
{
  kalman_interfaces__msg__MasterMessage__ARM_SEND_SPACEMOUSE = 180
};

/// Constant 'CAM_2DOF_SET'.
enum
{
  kalman_interfaces__msg__MasterMessage__CAM_2DOF_SET = 191
};

/// Constant 'DRILL_ARM'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_ARM = 208
};

/// Constant 'DRILL_B_BRIDGE_SET'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_B_BRIDGE_SET = 209
};

/// Constant 'DRILL_C_BRIDGE_SET'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_C_BRIDGE_SET = 210
};

/// Constant 'DRILL_SET_DRILL_GEAR'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_SET_DRILL_GEAR = 211
};

/// Constant 'DRILL_AUTONOMY'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_AUTONOMY = 213
};

/// Constant 'DRILL_TELEMETRY'.
enum
{
  kalman_interfaces__msg__MasterMessage__DRILL_TELEMETRY = 214
};

// Include directives for member types
// Member 'data'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in msg/MasterMessage in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__MasterMessage
{
  /// command number
  uint8_t cmd;
  /// command data
  rosidl_runtime_c__uint8__Sequence data;
} kalman_interfaces__msg__MasterMessage;

// Struct for a sequence of kalman_interfaces__msg__MasterMessage.
typedef struct kalman_interfaces__msg__MasterMessage__Sequence
{
  kalman_interfaces__msg__MasterMessage * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__MasterMessage__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_H_

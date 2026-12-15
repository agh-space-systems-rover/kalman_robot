// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/DrillTelemetry in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__DrillTelemetry
{
  float depth_mm;
  float rack_current;
  float drill_current;
  uint8_t flags;
  bool upper_limit_pressed;
  bool lower_limit_pressed;
  bool autonomy_active;
  bool based;
  uint8_t autonomy_state;
} kalman_interfaces__msg__DrillTelemetry;

// Struct for a sequence of kalman_interfaces__msg__DrillTelemetry.
typedef struct kalman_interfaces__msg__DrillTelemetry__Sequence
{
  kalman_interfaces__msg__DrillTelemetry * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__DrillTelemetry__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_H_

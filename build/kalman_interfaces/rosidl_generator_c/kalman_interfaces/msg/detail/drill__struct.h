// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/Drill.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/Drill in the package kalman_interfaces.
/**
  * float32 arm # [-1, 1]; positive = down
  * ^ From an old ERC 2025 drill prototype.
 */
typedef struct kalman_interfaces__msg__Drill
{
  /// [-1, 1]; positive = down
  float rack;
  /// [-1, 1]; positive = CCW rotation
  float drill;
} kalman_interfaces__msg__Drill;

// Struct for a sequence of kalman_interfaces__msg__Drill.
typedef struct kalman_interfaces__msg__Drill__Sequence
{
  kalman_interfaces__msg__Drill * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__Drill__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_H_

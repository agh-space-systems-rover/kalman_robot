// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/WheelTemperature.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/WheelTemperature in the package kalman_interfaces.
/**
  * wheel motor temperature in Kelvin
 */
typedef struct kalman_interfaces__msg__WheelTemperature
{
  float motor;
  /// swivel motor temperature in Kelvin
  float swivel;
} kalman_interfaces__msg__WheelTemperature;

// Struct for a sequence of kalman_interfaces__msg__WheelTemperature.
typedef struct kalman_interfaces__msg__WheelTemperature__Sequence
{
  kalman_interfaces__msg__WheelTemperature * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__WheelTemperature__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_H_

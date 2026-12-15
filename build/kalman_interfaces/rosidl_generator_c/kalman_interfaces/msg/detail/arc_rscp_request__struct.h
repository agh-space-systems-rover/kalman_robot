// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:msg/ArcRscpRequest.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_H_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'ARM_DISARM'.
enum
{
  kalman_interfaces__msg__ArcRscpRequest__ARM_DISARM = 0l
};

/// Constant 'SET_STAGE'.
enum
{
  kalman_interfaces__msg__ArcRscpRequest__SET_STAGE = 1l
};

/// Constant 'NAV_TO_GPS'.
enum
{
  kalman_interfaces__msg__ArcRscpRequest__NAV_TO_GPS = 2l
};

/// Constant 'SEARCH_AREA'.
enum
{
  kalman_interfaces__msg__ArcRscpRequest__SEARCH_AREA = 3l
};

/// Constant 'START_EXPLORATION'.
enum
{
  kalman_interfaces__msg__ArcRscpRequest__START_EXPLORATION = 4l
};

/// Struct defined in msg/ArcRscpRequest in the package kalman_interfaces.
typedef struct kalman_interfaces__msg__ArcRscpRequest
{
  int32_t type;
  /// ARM_DISARM
  bool arm;
  /// SET_STAGE
  uint32_t stage;
  /// NAV_TO_GPS
  double latitude;
  double longitude;
  /// SEARCH_AREA
  /// Reuse center from NAV_TO_GPS
  /// The radius (in meters).
  float radius;
} kalman_interfaces__msg__ArcRscpRequest;

// Struct for a sequence of kalman_interfaces__msg__ArcRscpRequest.
typedef struct kalman_interfaces__msg__ArcRscpRequest__Sequence
{
  kalman_interfaces__msg__ArcRscpRequest * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__msg__ArcRscpRequest__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_H_

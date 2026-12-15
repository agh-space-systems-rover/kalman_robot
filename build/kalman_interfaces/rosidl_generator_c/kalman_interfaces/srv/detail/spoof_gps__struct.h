// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:srv/SpoofGps.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_H_
#define KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'location'
#include "geographic_msgs/msg/detail/geo_point__struct.h"

/// Struct defined in srv/SpoofGps in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__SpoofGps_Request
{
  geographic_msgs__msg__GeoPoint location;
} kalman_interfaces__srv__SpoofGps_Request;

// Struct for a sequence of kalman_interfaces__srv__SpoofGps_Request.
typedef struct kalman_interfaces__srv__SpoofGps_Request__Sequence
{
  kalman_interfaces__srv__SpoofGps_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__SpoofGps_Request__Sequence;


// Constants defined in the message

/// Struct defined in srv/SpoofGps in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__SpoofGps_Response
{
  uint8_t structure_needs_at_least_one_member;
} kalman_interfaces__srv__SpoofGps_Response;

// Struct for a sequence of kalman_interfaces__srv__SpoofGps_Response.
typedef struct kalman_interfaces__srv__SpoofGps_Response__Sequence
{
  kalman_interfaces__srv__SpoofGps_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__SpoofGps_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_H_

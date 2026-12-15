// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:srv/SetFeed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__STRUCT_H_
#define KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in srv/SetFeed in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__SetFeed_Request
{
  /// 1 or 2
  uint8_t feed;
  /// 1 to 8; 0 = unchanged
  uint8_t camera;
  /// 1 to 40; 0 = unchanged
  uint8_t channel;
  /// 1 to 4; 0 = unchanged
  uint8_t power;
} kalman_interfaces__srv__SetFeed_Request;

// Struct for a sequence of kalman_interfaces__srv__SetFeed_Request.
typedef struct kalman_interfaces__srv__SetFeed_Request__Sequence
{
  kalman_interfaces__srv__SetFeed_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__SetFeed_Request__Sequence;


// Constants defined in the message

/// Struct defined in srv/SetFeed in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__SetFeed_Response
{
  uint8_t structure_needs_at_least_one_member;
} kalman_interfaces__srv__SetFeed_Response;

// Struct for a sequence of kalman_interfaces__srv__SetFeed_Response.
typedef struct kalman_interfaces__srv__SetFeed_Response__Sequence
{
  kalman_interfaces__srv__SetFeed_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__SetFeed_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__STRUCT_H_

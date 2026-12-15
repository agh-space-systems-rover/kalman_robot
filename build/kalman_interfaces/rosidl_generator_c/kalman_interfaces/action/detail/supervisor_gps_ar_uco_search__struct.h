// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:action/SupervisorGpsArUcoSearch.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__STRUCT_H_
#define KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'initial_location'
#include "geographic_msgs/msg/detail/geo_point__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal
{
  geographic_msgs__msg__GeoPoint initial_location;
  uint16_t marker_id;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence;


// Constants defined in the message

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Result
{
  uint8_t structure_needs_at_least_one_member;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Result;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_Result.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'state'
#include "rosidl_runtime_c/string.h"
// Member 'marker_location'
// already included above
// #include "geographic_msgs/msg/detail/geo_point__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback
{
  rosidl_runtime_c__String state;
  bool marker_found;
  geographic_msgs__msg__GeoPoint marker_location;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'goal'
#include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal goal;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response
{
  bool accepted;
  builtin_interfaces__msg__Time stamp;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'result'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response
{
  int8_t status;
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Result result;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'feedback'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.h"

/// Struct defined in action/SupervisorGpsArUcoSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback feedback;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage.
typedef struct kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence
{
  kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__STRUCT_H_

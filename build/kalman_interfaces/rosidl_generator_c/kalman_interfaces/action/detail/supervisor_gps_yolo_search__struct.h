// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:action/SupervisorGpsYoloSearch.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_YOLO_SEARCH__STRUCT_H_
#define KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_YOLO_SEARCH__STRUCT_H_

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
// Member 'object_class'
#include "rosidl_runtime_c/string.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Goal
{
  geographic_msgs__msg__GeoPoint initial_location;
  rosidl_runtime_c__String object_class;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Goal;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_Goal.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence;


// Constants defined in the message

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Result
{
  uint8_t structure_needs_at_least_one_member;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Result;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_Result.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'state'
// already included above
// #include "rosidl_runtime_c/string.h"
// Member 'object_location'
// already included above
// #include "geographic_msgs/msg/detail/geo_point__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback
{
  rosidl_runtime_c__String state;
  bool object_found;
  geographic_msgs__msg__GeoPoint object_location;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'goal'
#include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal goal;
} kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response
{
  bool accepted;
  builtin_interfaces__msg__Time stamp;
} kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
} kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'result'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response
{
  int8_t status;
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result result;
} kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'feedback'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__struct.h"

/// Struct defined in action/SupervisorGpsYoloSearch in the package kalman_interfaces.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback feedback;
} kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage;

// Struct for a sequence of kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage.
typedef struct kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence
{
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_YOLO_SEARCH__STRUCT_H_

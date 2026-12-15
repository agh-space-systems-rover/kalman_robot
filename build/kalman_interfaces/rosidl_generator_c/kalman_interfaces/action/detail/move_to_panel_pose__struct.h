// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:action/MoveToPanelPose.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__STRUCT_H_
#define KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'target_pose'
#include "geometry_msgs/msg/detail/pose__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_Goal
{
  geometry_msgs__msg__Pose target_pose;
} kalman_interfaces__action__MoveToPanelPose_Goal;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_Goal.
typedef struct kalman_interfaces__action__MoveToPanelPose_Goal__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_Goal * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_Goal__Sequence;


// Constants defined in the message

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_Result
{
  bool result;
} kalman_interfaces__action__MoveToPanelPose_Result;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_Result.
typedef struct kalman_interfaces__action__MoveToPanelPose_Result__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_Result * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_Result__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'progress'
#include "rosidl_runtime_c/string.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_Feedback
{
  rosidl_runtime_c__String progress;
} kalman_interfaces__action__MoveToPanelPose_Feedback;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_Feedback.
typedef struct kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_Feedback * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'goal'
#include "kalman_interfaces/action/detail/move_to_panel_pose__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_SendGoal_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__MoveToPanelPose_Goal goal;
} kalman_interfaces__action__MoveToPanelPose_SendGoal_Request;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_SendGoal_Request.
typedef struct kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_SendGoal_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_SendGoal_Response
{
  bool accepted;
  builtin_interfaces__msg__Time stamp;
} kalman_interfaces__action__MoveToPanelPose_SendGoal_Response;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_SendGoal_Response.
typedef struct kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_SendGoal_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_GetResult_Request
{
  unique_identifier_msgs__msg__UUID goal_id;
} kalman_interfaces__action__MoveToPanelPose_GetResult_Request;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_GetResult_Request.
typedef struct kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_GetResult_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'result'
// already included above
// #include "kalman_interfaces/action/detail/move_to_panel_pose__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_GetResult_Response
{
  int8_t status;
  kalman_interfaces__action__MoveToPanelPose_Result result;
} kalman_interfaces__action__MoveToPanelPose_GetResult_Response;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_GetResult_Response.
typedef struct kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_GetResult_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__struct.h"
// Member 'feedback'
// already included above
// #include "kalman_interfaces/action/detail/move_to_panel_pose__struct.h"

/// Struct defined in action/MoveToPanelPose in the package kalman_interfaces.
typedef struct kalman_interfaces__action__MoveToPanelPose_FeedbackMessage
{
  unique_identifier_msgs__msg__UUID goal_id;
  kalman_interfaces__action__MoveToPanelPose_Feedback feedback;
} kalman_interfaces__action__MoveToPanelPose_FeedbackMessage;

// Struct for a sequence of kalman_interfaces__action__MoveToPanelPose_FeedbackMessage.
typedef struct kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence
{
  kalman_interfaces__action__MoveToPanelPose_FeedbackMessage * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__STRUCT_H_

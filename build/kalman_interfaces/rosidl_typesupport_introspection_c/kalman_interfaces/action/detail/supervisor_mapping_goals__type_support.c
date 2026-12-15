// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from kalman_interfaces:action/SupervisorMappingGoals.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
#include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
#include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `goals`
#include "kalman_interfaces/msg/supervisor_mapping_goal.h"
// Member `goals`
#include "kalman_interfaces/msg/detail/supervisor_mapping_goal__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_Goal__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_Goal__fini(message_memory);
}

size_t kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__size_function__SupervisorMappingGoals_Goal__goals(
  const void * untyped_member)
{
  const kalman_interfaces__msg__SupervisorMappingGoal__Sequence * member =
    (const kalman_interfaces__msg__SupervisorMappingGoal__Sequence *)(untyped_member);
  return member->size;
}

const void * kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_const_function__SupervisorMappingGoals_Goal__goals(
  const void * untyped_member, size_t index)
{
  const kalman_interfaces__msg__SupervisorMappingGoal__Sequence * member =
    (const kalman_interfaces__msg__SupervisorMappingGoal__Sequence *)(untyped_member);
  return &member->data[index];
}

void * kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_function__SupervisorMappingGoals_Goal__goals(
  void * untyped_member, size_t index)
{
  kalman_interfaces__msg__SupervisorMappingGoal__Sequence * member =
    (kalman_interfaces__msg__SupervisorMappingGoal__Sequence *)(untyped_member);
  return &member->data[index];
}

void kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__fetch_function__SupervisorMappingGoals_Goal__goals(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const kalman_interfaces__msg__SupervisorMappingGoal * item =
    ((const kalman_interfaces__msg__SupervisorMappingGoal *)
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_const_function__SupervisorMappingGoals_Goal__goals(untyped_member, index));
  kalman_interfaces__msg__SupervisorMappingGoal * value =
    (kalman_interfaces__msg__SupervisorMappingGoal *)(untyped_value);
  *value = *item;
}

void kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__assign_function__SupervisorMappingGoals_Goal__goals(
  void * untyped_member, size_t index, const void * untyped_value)
{
  kalman_interfaces__msg__SupervisorMappingGoal * item =
    ((kalman_interfaces__msg__SupervisorMappingGoal *)
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_function__SupervisorMappingGoals_Goal__goals(untyped_member, index));
  const kalman_interfaces__msg__SupervisorMappingGoal * value =
    (const kalman_interfaces__msg__SupervisorMappingGoal *)(untyped_value);
  *item = *value;
}

bool kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__resize_function__SupervisorMappingGoals_Goal__goals(
  void * untyped_member, size_t size)
{
  kalman_interfaces__msg__SupervisorMappingGoal__Sequence * member =
    (kalman_interfaces__msg__SupervisorMappingGoal__Sequence *)(untyped_member);
  kalman_interfaces__msg__SupervisorMappingGoal__Sequence__fini(member);
  return kalman_interfaces__msg__SupervisorMappingGoal__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_member_array[1] = {
  {
    "goals",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_Goal, goals),  // bytes offset in struct
    NULL,  // default value
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__size_function__SupervisorMappingGoals_Goal__goals,  // size() function pointer
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_const_function__SupervisorMappingGoals_Goal__goals,  // get_const(index) function pointer
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__get_function__SupervisorMappingGoals_Goal__goals,  // get(index) function pointer
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__fetch_function__SupervisorMappingGoals_Goal__goals,  // fetch(index, &value) function pointer
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__assign_function__SupervisorMappingGoals_Goal__goals,  // assign(index, value) function pointer
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__resize_function__SupervisorMappingGoals_Goal__goals  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_Goal",  // message name
  1,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_Goal),
  kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Goal)() {
  kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, msg, SupervisorMappingGoal)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_Goal__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Goal_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_Result__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_Result__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_member_array[1] = {
  {
    "structure_needs_at_least_one_member",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT8,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_Result, structure_needs_at_least_one_member),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_Result",  // message name
  1,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_Result),
  kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Result)() {
  if (!kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_Result__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Result_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `state`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_Feedback__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_Feedback__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_member_array[2] = {
  {
    "state",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_Feedback, state),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "current_goal",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT8,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_Feedback, current_goal),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_Feedback",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_Feedback),
  kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Feedback)() {
  if (!kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_Feedback__rosidl_typesupport_introspection_c__SupervisorMappingGoals_Feedback_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `goal_id`
#include "unique_identifier_msgs/msg/uuid.h"
// Member `goal_id`
#include "unique_identifier_msgs/msg/detail/uuid__rosidl_typesupport_introspection_c.h"
// Member `goal`
#include "kalman_interfaces/action/supervisor_mapping_goals.h"
// Member `goal`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_member_array[2] = {
  {
    "goal_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request, goal_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "goal",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request, goal),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_SendGoal_Request",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request),
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Request)() {
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, unique_identifier_msgs, msg, UUID)();
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Goal)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `stamp`
#include "builtin_interfaces/msg/time.h"
// Member `stamp`
#include "builtin_interfaces/msg/detail/time__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_member_array[2] = {
  {
    "accepted",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response, accepted),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "stamp",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response, stamp),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_SendGoal_Response",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response),
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Response)() {
  kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, builtin_interfaces, msg, Time)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_members = {
  "kalman_interfaces__action",  // service namespace
  "SupervisorMappingGoals_SendGoal",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Request_message_type_support_handle,
  NULL  // response message
  // kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_Response_message_type_support_handle
};

static rosidl_service_type_support_t kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_type_support_handle = {
  0,
  &kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal)() {
  if (!kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_SendGoal_Response)()->data;
  }

  return &kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_SendGoal_service_type_support_handle;
}

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/uuid.h"
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_member_array[1] = {
  {
    "goal_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request, goal_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_GetResult_Request",  // message name
  1,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request),
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Request)() {
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, unique_identifier_msgs, msg, UUID)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `result`
// already included above
// #include "kalman_interfaces/action/supervisor_mapping_goals.h"
// Member `result`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_member_array[2] = {
  {
    "status",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT8,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response, status),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "result",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response, result),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_GetResult_Response",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response),
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Response)() {
  kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Result)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_members = {
  "kalman_interfaces__action",  // service namespace
  "SupervisorMappingGoals_GetResult",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Request_message_type_support_handle,
  NULL  // response message
  // kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_Response_message_type_support_handle
};

static rosidl_service_type_support_t kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_type_support_handle = {
  0,
  &kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult)() {
  if (!kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_GetResult_Response)()->data;
  }

  return &kalman_interfaces__action__detail__supervisor_mapping_goals__rosidl_typesupport_introspection_c__SupervisorMappingGoals_GetResult_service_type_support_handle;
}

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__functions.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__struct.h"


// Include directives for member types
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/uuid.h"
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__rosidl_typesupport_introspection_c.h"
// Member `feedback`
// already included above
// #include "kalman_interfaces/action/supervisor_mapping_goals.h"
// Member `feedback`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_mapping_goals__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__init(message_memory);
}

void kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_fini_function(void * message_memory)
{
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_member_array[2] = {
  {
    "goal_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage, goal_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "feedback",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage, feedback),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_members = {
  "kalman_interfaces__action",  // message namespace
  "SupervisorMappingGoals_FeedbackMessage",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage),
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_member_array,  // message members
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_type_support_handle = {
  0,
  &kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_FeedbackMessage)() {
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, unique_identifier_msgs, msg, UUID)();
  kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, action, SupervisorMappingGoals_Feedback)();
  if (!kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__rosidl_typesupport_introspection_c__SupervisorMappingGoals_FeedbackMessage_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

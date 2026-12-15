// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from kalman_interfaces:action/SupervisorGpsArUcoSearch.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_Goal_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal(_init);
}

void SupervisorGpsArUcoSearch_Goal_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_Goal();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_Goal_message_member_array[2] = {
  {
    "initial_location",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<geographic_msgs::msg::GeoPoint>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal, initial_location),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "marker_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT16,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal, marker_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_Goal_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_Goal",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal),
  SupervisorGpsArUcoSearch_Goal_message_member_array,  // message members
  SupervisorGpsArUcoSearch_Goal_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_Goal_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_Goal_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_Goal_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Goal_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_Goal)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Goal_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_Result_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_Result(_init);
}

void SupervisorGpsArUcoSearch_Result_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_Result();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_Result_message_member_array[1] = {
  {
    "structure_needs_at_least_one_member",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_UINT8,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Result, structure_needs_at_least_one_member),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_Result_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_Result",  // message name
  1,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Result),
  SupervisorGpsArUcoSearch_Result_message_member_array,  // message members
  SupervisorGpsArUcoSearch_Result_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_Result_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_Result_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_Result_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Result_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_Result)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Result_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_Feedback_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback(_init);
}

void SupervisorGpsArUcoSearch_Feedback_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_Feedback();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_Feedback_message_member_array[3] = {
  {
    "state",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback, state),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "marker_found",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback, marker_found),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "marker_location",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<geographic_msgs::msg::GeoPoint>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback, marker_location),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_Feedback_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_Feedback",  // message name
  3,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback),
  SupervisorGpsArUcoSearch_Feedback_message_member_array,  // message members
  SupervisorGpsArUcoSearch_Feedback_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_Feedback_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_Feedback_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_Feedback_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Feedback_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_Feedback)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_Feedback_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_SendGoal_Request_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request(_init);
}

void SupervisorGpsArUcoSearch_SendGoal_Request_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_SendGoal_Request();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_SendGoal_Request_message_member_array[2] = {
  {
    "goal_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<unique_identifier_msgs::msg::UUID>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request, goal_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "goal",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request, goal),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_SendGoal_Request_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_SendGoal_Request",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request),
  SupervisorGpsArUcoSearch_SendGoal_Request_message_member_array,  // message members
  SupervisorGpsArUcoSearch_SendGoal_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_SendGoal_Request_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_SendGoal_Request_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_SendGoal_Request_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_SendGoal_Request_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_SendGoal_Request)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_SendGoal_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_SendGoal_Response_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response(_init);
}

void SupervisorGpsArUcoSearch_SendGoal_Response_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_SendGoal_Response();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_SendGoal_Response_message_member_array[2] = {
  {
    "accepted",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response, accepted),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "stamp",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<builtin_interfaces::msg::Time>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response, stamp),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_SendGoal_Response_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_SendGoal_Response",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response),
  SupervisorGpsArUcoSearch_SendGoal_Response_message_member_array,  // message members
  SupervisorGpsArUcoSearch_SendGoal_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_SendGoal_Response_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_SendGoal_Response_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_SendGoal_Response_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_SendGoal_Response_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_SendGoal_Response)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_SendGoal_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/service_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/service_type_support_decl.hpp"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

// this is intentionally not const to allow initialization later to prevent an initialization race
static ::rosidl_typesupport_introspection_cpp::ServiceMembers SupervisorGpsArUcoSearch_SendGoal_service_members = {
  "kalman_interfaces::action",  // service namespace
  "SupervisorGpsArUcoSearch_SendGoal",  // service name
  // these two fields are initialized below on the first access
  // see get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>()
  nullptr,  // request message
  nullptr  // response message
};

static const rosidl_service_type_support_t SupervisorGpsArUcoSearch_SendGoal_service_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_SendGoal_service_members,
  get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>()
{
  // get a handle to the value to be returned
  auto service_type_support =
    &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_SendGoal_service_type_support_handle;
  // get a non-const and properly typed version of the data void *
  auto service_members = const_cast<::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
    static_cast<const ::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
      service_type_support->data));
  // make sure that both the request_members_ and the response_members_ are initialized
  // if they are not, initialize them
  if (
    service_members->request_members_ == nullptr ||
    service_members->response_members_ == nullptr)
  {
    // initialize the request_members_ with the static function from the external library
    service_members->request_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request
      >()->data
      );
    // initialize the response_members_ with the static function from the external library
    service_members->response_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response
      >()->data
      );
  }
  // finally return the properly initialized service_type_support handle
  return service_type_support;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_SendGoal)() {
  return ::rosidl_typesupport_introspection_cpp::get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>();
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_GetResult_Request_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request(_init);
}

void SupervisorGpsArUcoSearch_GetResult_Request_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_GetResult_Request();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_GetResult_Request_message_member_array[1] = {
  {
    "goal_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<unique_identifier_msgs::msg::UUID>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request, goal_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_GetResult_Request_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_GetResult_Request",  // message name
  1,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request),
  SupervisorGpsArUcoSearch_GetResult_Request_message_member_array,  // message members
  SupervisorGpsArUcoSearch_GetResult_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_GetResult_Request_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_GetResult_Request_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_GetResult_Request_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_GetResult_Request_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_GetResult_Request)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_GetResult_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_GetResult_Response_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response(_init);
}

void SupervisorGpsArUcoSearch_GetResult_Response_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_GetResult_Response();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_GetResult_Response_message_member_array[2] = {
  {
    "status",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_INT8,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response, status),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "result",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response, result),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_GetResult_Response_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_GetResult_Response",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response),
  SupervisorGpsArUcoSearch_GetResult_Response_message_member_array,  // message members
  SupervisorGpsArUcoSearch_GetResult_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_GetResult_Response_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_GetResult_Response_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_GetResult_Response_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_GetResult_Response_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_GetResult_Response)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_GetResult_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/service_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/service_type_support_decl.hpp"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

// this is intentionally not const to allow initialization later to prevent an initialization race
static ::rosidl_typesupport_introspection_cpp::ServiceMembers SupervisorGpsArUcoSearch_GetResult_service_members = {
  "kalman_interfaces::action",  // service namespace
  "SupervisorGpsArUcoSearch_GetResult",  // service name
  // these two fields are initialized below on the first access
  // see get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>()
  nullptr,  // request message
  nullptr  // response message
};

static const rosidl_service_type_support_t SupervisorGpsArUcoSearch_GetResult_service_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_GetResult_service_members,
  get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>()
{
  // get a handle to the value to be returned
  auto service_type_support =
    &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_GetResult_service_type_support_handle;
  // get a non-const and properly typed version of the data void *
  auto service_members = const_cast<::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
    static_cast<const ::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
      service_type_support->data));
  // make sure that both the request_members_ and the response_members_ are initialized
  // if they are not, initialize them
  if (
    service_members->request_members_ == nullptr ||
    service_members->response_members_ == nullptr)
  {
    // initialize the request_members_ with the static function from the external library
    service_members->request_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request
      >()->data
      );
    // initialize the response_members_ with the static function from the external library
    service_members->response_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response
      >()->data
      );
  }
  // finally return the properly initialized service_type_support handle
  return service_type_support;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_GetResult)() {
  return ::rosidl_typesupport_introspection_cpp::get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>();
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_introspection_cpp
{

void SupervisorGpsArUcoSearch_FeedbackMessage_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage(_init);
}

void SupervisorGpsArUcoSearch_FeedbackMessage_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage *>(message_memory);
  typed_message->~SupervisorGpsArUcoSearch_FeedbackMessage();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember SupervisorGpsArUcoSearch_FeedbackMessage_message_member_array[2] = {
  {
    "goal_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<unique_identifier_msgs::msg::UUID>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage, goal_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "feedback",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage, feedback),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers SupervisorGpsArUcoSearch_FeedbackMessage_message_members = {
  "kalman_interfaces::action",  // message namespace
  "SupervisorGpsArUcoSearch_FeedbackMessage",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage),
  SupervisorGpsArUcoSearch_FeedbackMessage_message_member_array,  // message members
  SupervisorGpsArUcoSearch_FeedbackMessage_init_function,  // function to initialize message memory (memory has to be allocated)
  SupervisorGpsArUcoSearch_FeedbackMessage_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t SupervisorGpsArUcoSearch_FeedbackMessage_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &SupervisorGpsArUcoSearch_FeedbackMessage_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace action

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_FeedbackMessage_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsArUcoSearch_FeedbackMessage)() {
  return &::kalman_interfaces::action::rosidl_typesupport_introspection_cpp::SupervisorGpsArUcoSearch_FeedbackMessage_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

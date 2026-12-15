// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from kalman_interfaces:msg/ArmValues.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "kalman_interfaces/msg/detail/arm_values__rosidl_typesupport_introspection_c.h"
#include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "kalman_interfaces/msg/detail/arm_values__functions.h"
#include "kalman_interfaces/msg/detail/arm_values__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__msg__ArmValues__init(message_memory);
}

void kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_fini_function(void * message_memory)
{
  kalman_interfaces__msg__ArmValues__fini(message_memory);
}

size_t kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__size_function__ArmValues__joints(
  const void * untyped_member)
{
  (void)untyped_member;
  return 6;
}

const void * kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_const_function__ArmValues__joints(
  const void * untyped_member, size_t index)
{
  const float * member =
    (const float *)(untyped_member);
  return &member[index];
}

void * kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_function__ArmValues__joints(
  void * untyped_member, size_t index)
{
  float * member =
    (float *)(untyped_member);
  return &member[index];
}

void kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__fetch_function__ArmValues__joints(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const float * item =
    ((const float *)
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_const_function__ArmValues__joints(untyped_member, index));
  float * value =
    (float *)(untyped_value);
  *value = *item;
}

void kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__assign_function__ArmValues__joints(
  void * untyped_member, size_t index, const void * untyped_value)
{
  float * item =
    ((float *)
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_function__ArmValues__joints(untyped_member, index));
  const float * value =
    (const float *)(untyped_value);
  *item = *value;
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_member_array[3] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmValues, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joints",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    6,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmValues, joints),  // bytes offset in struct
    NULL,  // default value
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__size_function__ArmValues__joints,  // size() function pointer
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_const_function__ArmValues__joints,  // get_const(index) function pointer
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__get_function__ArmValues__joints,  // get(index) function pointer
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__fetch_function__ArmValues__joints,  // fetch(index, &value) function pointer
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__assign_function__ArmValues__joints,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "jaw",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmValues, jaw),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_members = {
  "kalman_interfaces__msg",  // message namespace
  "ArmValues",  // message name
  3,  // number of fields
  sizeof(kalman_interfaces__msg__ArmValues),
  kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_member_array,  // message members
  kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_type_support_handle = {
  0,
  &kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, msg, ArmValues)() {
  kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  if (!kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__msg__ArmValues__rosidl_typesupport_introspection_c__ArmValues_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

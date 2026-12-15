// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from kalman_interfaces:msg/ArmFkCommand.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "kalman_interfaces/msg/detail/arm_fk_command__rosidl_typesupport_introspection_c.h"
#include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "kalman_interfaces/msg/detail/arm_fk_command__functions.h"
#include "kalman_interfaces/msg/detail/arm_fk_command__struct.h"


#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__msg__ArmFkCommand__init(message_memory);
}

void kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_fini_function(void * message_memory)
{
  kalman_interfaces__msg__ArmFkCommand__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_member_array[7] = {
  {
    "gripper",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, gripper),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_1",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_1),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_2",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_2),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_3",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_3),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_4",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_4),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_5",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_5),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_6",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__ArmFkCommand, joint_6),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_members = {
  "kalman_interfaces__msg",  // message namespace
  "ArmFkCommand",  // message name
  7,  // number of fields
  sizeof(kalman_interfaces__msg__ArmFkCommand),
  kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_member_array,  // message members
  kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_type_support_handle = {
  0,
  &kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, msg, ArmFkCommand)() {
  if (!kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__msg__ArmFkCommand__rosidl_typesupport_introspection_c__ArmFkCommand_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

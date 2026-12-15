// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from kalman_interfaces:msg/InstanceContourArray.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "kalman_interfaces/msg/detail/instance_contour_array__rosidl_typesupport_introspection_c.h"
#include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "kalman_interfaces/msg/detail/instance_contour_array__functions.h"
#include "kalman_interfaces/msg/detail/instance_contour_array__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `instances`
#include "kalman_interfaces/msg/instance_contour.h"
// Member `instances`
#include "kalman_interfaces/msg/detail/instance_contour__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__msg__InstanceContourArray__init(message_memory);
}

void kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_fini_function(void * message_memory)
{
  kalman_interfaces__msg__InstanceContourArray__fini(message_memory);
}

size_t kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__size_function__InstanceContourArray__instances(
  const void * untyped_member)
{
  const kalman_interfaces__msg__InstanceContour__Sequence * member =
    (const kalman_interfaces__msg__InstanceContour__Sequence *)(untyped_member);
  return member->size;
}

const void * kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_const_function__InstanceContourArray__instances(
  const void * untyped_member, size_t index)
{
  const kalman_interfaces__msg__InstanceContour__Sequence * member =
    (const kalman_interfaces__msg__InstanceContour__Sequence *)(untyped_member);
  return &member->data[index];
}

void * kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_function__InstanceContourArray__instances(
  void * untyped_member, size_t index)
{
  kalman_interfaces__msg__InstanceContour__Sequence * member =
    (kalman_interfaces__msg__InstanceContour__Sequence *)(untyped_member);
  return &member->data[index];
}

void kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__fetch_function__InstanceContourArray__instances(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const kalman_interfaces__msg__InstanceContour * item =
    ((const kalman_interfaces__msg__InstanceContour *)
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_const_function__InstanceContourArray__instances(untyped_member, index));
  kalman_interfaces__msg__InstanceContour * value =
    (kalman_interfaces__msg__InstanceContour *)(untyped_value);
  *value = *item;
}

void kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__assign_function__InstanceContourArray__instances(
  void * untyped_member, size_t index, const void * untyped_value)
{
  kalman_interfaces__msg__InstanceContour * item =
    ((kalman_interfaces__msg__InstanceContour *)
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_function__InstanceContourArray__instances(untyped_member, index));
  const kalman_interfaces__msg__InstanceContour * value =
    (const kalman_interfaces__msg__InstanceContour *)(untyped_value);
  *item = *value;
}

bool kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__resize_function__InstanceContourArray__instances(
  void * untyped_member, size_t size)
{
  kalman_interfaces__msg__InstanceContour__Sequence * member =
    (kalman_interfaces__msg__InstanceContour__Sequence *)(untyped_member);
  kalman_interfaces__msg__InstanceContour__Sequence__fini(member);
  return kalman_interfaces__msg__InstanceContour__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_member_array[4] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__InstanceContourArray, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "image_width",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__InstanceContourArray, image_width),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "image_height",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__InstanceContourArray, image_height),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "instances",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__msg__InstanceContourArray, instances),  // bytes offset in struct
    NULL,  // default value
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__size_function__InstanceContourArray__instances,  // size() function pointer
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_const_function__InstanceContourArray__instances,  // get_const(index) function pointer
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__get_function__InstanceContourArray__instances,  // get(index) function pointer
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__fetch_function__InstanceContourArray__instances,  // fetch(index, &value) function pointer
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__assign_function__InstanceContourArray__instances,  // assign(index, value) function pointer
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__resize_function__InstanceContourArray__instances  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_members = {
  "kalman_interfaces__msg",  // message namespace
  "InstanceContourArray",  // message name
  4,  // number of fields
  sizeof(kalman_interfaces__msg__InstanceContourArray),
  kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_member_array,  // message members
  kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_type_support_handle = {
  0,
  &kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, msg, InstanceContourArray)() {
  kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_member_array[3].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, msg, InstanceContour)();
  if (!kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__msg__InstanceContourArray__rosidl_typesupport_introspection_c__InstanceContourArray_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

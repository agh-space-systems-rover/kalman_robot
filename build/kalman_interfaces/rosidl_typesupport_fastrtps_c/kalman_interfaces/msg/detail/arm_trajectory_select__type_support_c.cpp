// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from kalman_interfaces:msg/ArmTrajectorySelect.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/arm_trajectory_select__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "kalman_interfaces/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "kalman_interfaces/msg/detail/arm_trajectory_select__struct.h"
#include "kalman_interfaces/msg/detail/arm_trajectory_select__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif


// forward declare type support functions


using _ArmTrajectorySelect__ros_msg_type = kalman_interfaces__msg__ArmTrajectorySelect;

static bool _ArmTrajectorySelect__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _ArmTrajectorySelect__ros_msg_type * ros_message = static_cast<const _ArmTrajectorySelect__ros_msg_type *>(untyped_ros_message);
  // Field name: trajectory_id
  {
    cdr << ros_message->trajectory_id;
  }

  return true;
}

static bool _ArmTrajectorySelect__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _ArmTrajectorySelect__ros_msg_type * ros_message = static_cast<_ArmTrajectorySelect__ros_msg_type *>(untyped_ros_message);
  // Field name: trajectory_id
  {
    cdr >> ros_message->trajectory_id;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t get_serialized_size_kalman_interfaces__msg__ArmTrajectorySelect(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _ArmTrajectorySelect__ros_msg_type * ros_message = static_cast<const _ArmTrajectorySelect__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name trajectory_id
  {
    size_t item_size = sizeof(ros_message->trajectory_id);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _ArmTrajectorySelect__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_kalman_interfaces__msg__ArmTrajectorySelect(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t max_serialized_size_kalman_interfaces__msg__ArmTrajectorySelect(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // member: trajectory_id
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = kalman_interfaces__msg__ArmTrajectorySelect;
    is_plain =
      (
      offsetof(DataType, trajectory_id) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _ArmTrajectorySelect__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_kalman_interfaces__msg__ArmTrajectorySelect(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_ArmTrajectorySelect = {
  "kalman_interfaces::msg",
  "ArmTrajectorySelect",
  _ArmTrajectorySelect__cdr_serialize,
  _ArmTrajectorySelect__cdr_deserialize,
  _ArmTrajectorySelect__get_serialized_size,
  _ArmTrajectorySelect__max_serialized_size
};

static rosidl_message_type_support_t _ArmTrajectorySelect__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_ArmTrajectorySelect,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, kalman_interfaces, msg, ArmTrajectorySelect)() {
  return &_ArmTrajectorySelect__type_support;
}

#if defined(__cplusplus)
}
#endif

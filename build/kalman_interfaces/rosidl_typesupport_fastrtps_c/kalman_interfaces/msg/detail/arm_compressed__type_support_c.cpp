// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from kalman_interfaces:msg/ArmCompressed.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/arm_compressed__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "kalman_interfaces/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "kalman_interfaces/msg/detail/arm_compressed__struct.h"
#include "kalman_interfaces/msg/detail/arm_compressed__functions.h"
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

#include "rosidl_runtime_c/primitives_sequence.h"  // joints_data
#include "rosidl_runtime_c/primitives_sequence_functions.h"  // joints_data

// forward declare type support functions


using _ArmCompressed__ros_msg_type = kalman_interfaces__msg__ArmCompressed;

static bool _ArmCompressed__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _ArmCompressed__ros_msg_type * ros_message = static_cast<const _ArmCompressed__ros_msg_type *>(untyped_ros_message);
  // Field name: joints_mask
  {
    cdr << ros_message->joints_mask;
  }

  // Field name: joints_data
  {
    size_t size = ros_message->joints_data.size;
    auto array_ptr = ros_message->joints_data.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  return true;
}

static bool _ArmCompressed__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _ArmCompressed__ros_msg_type * ros_message = static_cast<_ArmCompressed__ros_msg_type *>(untyped_ros_message);
  // Field name: joints_mask
  {
    cdr >> ros_message->joints_mask;
  }

  // Field name: joints_data
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->joints_data.data) {
      rosidl_runtime_c__uint8__Sequence__fini(&ros_message->joints_data);
    }
    if (!rosidl_runtime_c__uint8__Sequence__init(&ros_message->joints_data, size)) {
      fprintf(stderr, "failed to create array for field 'joints_data'");
      return false;
    }
    auto array_ptr = ros_message->joints_data.data;
    cdr.deserializeArray(array_ptr, size);
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t get_serialized_size_kalman_interfaces__msg__ArmCompressed(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _ArmCompressed__ros_msg_type * ros_message = static_cast<const _ArmCompressed__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name joints_mask
  {
    size_t item_size = sizeof(ros_message->joints_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name joints_data
  {
    size_t array_size = ros_message->joints_data.size;
    auto array_ptr = ros_message->joints_data.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _ArmCompressed__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_kalman_interfaces__msg__ArmCompressed(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t max_serialized_size_kalman_interfaces__msg__ArmCompressed(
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

  // member: joints_mask
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: joints_data
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = kalman_interfaces__msg__ArmCompressed;
    is_plain =
      (
      offsetof(DataType, joints_data) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _ArmCompressed__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_kalman_interfaces__msg__ArmCompressed(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_ArmCompressed = {
  "kalman_interfaces::msg",
  "ArmCompressed",
  _ArmCompressed__cdr_serialize,
  _ArmCompressed__cdr_deserialize,
  _ArmCompressed__get_serialized_size,
  _ArmCompressed__max_serialized_size
};

static rosidl_message_type_support_t _ArmCompressed__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_ArmCompressed,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, kalman_interfaces, msg, ArmCompressed)() {
  return &_ArmCompressed__type_support;
}

#if defined(__cplusplus)
}
#endif

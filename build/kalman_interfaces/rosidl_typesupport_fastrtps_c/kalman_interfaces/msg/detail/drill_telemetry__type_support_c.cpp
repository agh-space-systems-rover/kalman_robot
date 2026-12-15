// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/drill_telemetry__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "kalman_interfaces/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "kalman_interfaces/msg/detail/drill_telemetry__struct.h"
#include "kalman_interfaces/msg/detail/drill_telemetry__functions.h"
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


using _DrillTelemetry__ros_msg_type = kalman_interfaces__msg__DrillTelemetry;

static bool _DrillTelemetry__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _DrillTelemetry__ros_msg_type * ros_message = static_cast<const _DrillTelemetry__ros_msg_type *>(untyped_ros_message);
  // Field name: depth_mm
  {
    cdr << ros_message->depth_mm;
  }

  // Field name: rack_current
  {
    cdr << ros_message->rack_current;
  }

  // Field name: drill_current
  {
    cdr << ros_message->drill_current;
  }

  // Field name: flags
  {
    cdr << ros_message->flags;
  }

  // Field name: upper_limit_pressed
  {
    cdr << (ros_message->upper_limit_pressed ? true : false);
  }

  // Field name: lower_limit_pressed
  {
    cdr << (ros_message->lower_limit_pressed ? true : false);
  }

  // Field name: autonomy_active
  {
    cdr << (ros_message->autonomy_active ? true : false);
  }

  // Field name: based
  {
    cdr << (ros_message->based ? true : false);
  }

  // Field name: autonomy_state
  {
    cdr << ros_message->autonomy_state;
  }

  return true;
}

static bool _DrillTelemetry__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _DrillTelemetry__ros_msg_type * ros_message = static_cast<_DrillTelemetry__ros_msg_type *>(untyped_ros_message);
  // Field name: depth_mm
  {
    cdr >> ros_message->depth_mm;
  }

  // Field name: rack_current
  {
    cdr >> ros_message->rack_current;
  }

  // Field name: drill_current
  {
    cdr >> ros_message->drill_current;
  }

  // Field name: flags
  {
    cdr >> ros_message->flags;
  }

  // Field name: upper_limit_pressed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->upper_limit_pressed = tmp ? true : false;
  }

  // Field name: lower_limit_pressed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->lower_limit_pressed = tmp ? true : false;
  }

  // Field name: autonomy_active
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->autonomy_active = tmp ? true : false;
  }

  // Field name: based
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->based = tmp ? true : false;
  }

  // Field name: autonomy_state
  {
    cdr >> ros_message->autonomy_state;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t get_serialized_size_kalman_interfaces__msg__DrillTelemetry(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _DrillTelemetry__ros_msg_type * ros_message = static_cast<const _DrillTelemetry__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name depth_mm
  {
    size_t item_size = sizeof(ros_message->depth_mm);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name rack_current
  {
    size_t item_size = sizeof(ros_message->rack_current);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name drill_current
  {
    size_t item_size = sizeof(ros_message->drill_current);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name flags
  {
    size_t item_size = sizeof(ros_message->flags);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name upper_limit_pressed
  {
    size_t item_size = sizeof(ros_message->upper_limit_pressed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name lower_limit_pressed
  {
    size_t item_size = sizeof(ros_message->lower_limit_pressed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name autonomy_active
  {
    size_t item_size = sizeof(ros_message->autonomy_active);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name based
  {
    size_t item_size = sizeof(ros_message->based);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name autonomy_state
  {
    size_t item_size = sizeof(ros_message->autonomy_state);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _DrillTelemetry__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_kalman_interfaces__msg__DrillTelemetry(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_kalman_interfaces
size_t max_serialized_size_kalman_interfaces__msg__DrillTelemetry(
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

  // member: depth_mm
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: rack_current
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: drill_current
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: flags
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: upper_limit_pressed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: lower_limit_pressed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: autonomy_active
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: based
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: autonomy_state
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
    using DataType = kalman_interfaces__msg__DrillTelemetry;
    is_plain =
      (
      offsetof(DataType, autonomy_state) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _DrillTelemetry__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_kalman_interfaces__msg__DrillTelemetry(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_DrillTelemetry = {
  "kalman_interfaces::msg",
  "DrillTelemetry",
  _DrillTelemetry__cdr_serialize,
  _DrillTelemetry__cdr_deserialize,
  _DrillTelemetry__get_serialized_size,
  _DrillTelemetry__max_serialized_size
};

static rosidl_message_type_support_t _DrillTelemetry__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_DrillTelemetry,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, kalman_interfaces, msg, DrillTelemetry)() {
  return &_DrillTelemetry__type_support;
}

#if defined(__cplusplus)
}
#endif

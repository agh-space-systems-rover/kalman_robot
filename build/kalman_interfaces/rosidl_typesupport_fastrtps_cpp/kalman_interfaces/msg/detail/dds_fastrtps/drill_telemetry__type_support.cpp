// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__type_support.cpp.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/drill_telemetry__rosidl_typesupport_fastrtps_cpp.hpp"
#include "kalman_interfaces/msg/detail/drill_telemetry__struct.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_fastrtps_cpp/identifier.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_fastrtps_cpp/wstring_conversion.hpp"
#include "fastcdr/Cdr.h"


// forward declaration of message dependencies and their conversion functions

namespace kalman_interfaces
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_kalman_interfaces
cdr_serialize(
  const kalman_interfaces::msg::DrillTelemetry & ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Member: depth_mm
  cdr << ros_message.depth_mm;
  // Member: rack_current
  cdr << ros_message.rack_current;
  // Member: drill_current
  cdr << ros_message.drill_current;
  // Member: flags
  cdr << ros_message.flags;
  // Member: upper_limit_pressed
  cdr << (ros_message.upper_limit_pressed ? true : false);
  // Member: lower_limit_pressed
  cdr << (ros_message.lower_limit_pressed ? true : false);
  // Member: autonomy_active
  cdr << (ros_message.autonomy_active ? true : false);
  // Member: based
  cdr << (ros_message.based ? true : false);
  // Member: autonomy_state
  cdr << ros_message.autonomy_state;
  return true;
}

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_kalman_interfaces
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  kalman_interfaces::msg::DrillTelemetry & ros_message)
{
  // Member: depth_mm
  cdr >> ros_message.depth_mm;

  // Member: rack_current
  cdr >> ros_message.rack_current;

  // Member: drill_current
  cdr >> ros_message.drill_current;

  // Member: flags
  cdr >> ros_message.flags;

  // Member: upper_limit_pressed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.upper_limit_pressed = tmp ? true : false;
  }

  // Member: lower_limit_pressed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.lower_limit_pressed = tmp ? true : false;
  }

  // Member: autonomy_active
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.autonomy_active = tmp ? true : false;
  }

  // Member: based
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.based = tmp ? true : false;
  }

  // Member: autonomy_state
  cdr >> ros_message.autonomy_state;

  return true;
}  // NOLINT(readability/fn_size)

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_kalman_interfaces
get_serialized_size(
  const kalman_interfaces::msg::DrillTelemetry & ros_message,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Member: depth_mm
  {
    size_t item_size = sizeof(ros_message.depth_mm);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: rack_current
  {
    size_t item_size = sizeof(ros_message.rack_current);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: drill_current
  {
    size_t item_size = sizeof(ros_message.drill_current);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: flags
  {
    size_t item_size = sizeof(ros_message.flags);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: upper_limit_pressed
  {
    size_t item_size = sizeof(ros_message.upper_limit_pressed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: lower_limit_pressed
  {
    size_t item_size = sizeof(ros_message.lower_limit_pressed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: autonomy_active
  {
    size_t item_size = sizeof(ros_message.autonomy_active);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: based
  {
    size_t item_size = sizeof(ros_message.based);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: autonomy_state
  {
    size_t item_size = sizeof(ros_message.autonomy_state);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_kalman_interfaces
max_serialized_size_DrillTelemetry(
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


  // Member: depth_mm
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Member: rack_current
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Member: drill_current
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Member: flags
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: upper_limit_pressed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: lower_limit_pressed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: autonomy_active
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: based
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: autonomy_state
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
    using DataType = kalman_interfaces::msg::DrillTelemetry;
    is_plain =
      (
      offsetof(DataType, autonomy_state) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static bool _DrillTelemetry__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  auto typed_message =
    static_cast<const kalman_interfaces::msg::DrillTelemetry *>(
    untyped_ros_message);
  return cdr_serialize(*typed_message, cdr);
}

static bool _DrillTelemetry__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  auto typed_message =
    static_cast<kalman_interfaces::msg::DrillTelemetry *>(
    untyped_ros_message);
  return cdr_deserialize(cdr, *typed_message);
}

static uint32_t _DrillTelemetry__get_serialized_size(
  const void * untyped_ros_message)
{
  auto typed_message =
    static_cast<const kalman_interfaces::msg::DrillTelemetry *>(
    untyped_ros_message);
  return static_cast<uint32_t>(get_serialized_size(*typed_message, 0));
}

static size_t _DrillTelemetry__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_DrillTelemetry(full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}

static message_type_support_callbacks_t _DrillTelemetry__callbacks = {
  "kalman_interfaces::msg",
  "DrillTelemetry",
  _DrillTelemetry__cdr_serialize,
  _DrillTelemetry__cdr_deserialize,
  _DrillTelemetry__get_serialized_size,
  _DrillTelemetry__max_serialized_size
};

static rosidl_message_type_support_t _DrillTelemetry__handle = {
  rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
  &_DrillTelemetry__callbacks,
  get_message_typesupport_handle_function,
};

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace kalman_interfaces

namespace rosidl_typesupport_fastrtps_cpp
{

template<>
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::msg::DrillTelemetry>()
{
  return &kalman_interfaces::msg::typesupport_fastrtps_cpp::_DrillTelemetry__handle;
}

}  // namespace rosidl_typesupport_fastrtps_cpp

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, msg, DrillTelemetry)() {
  return &kalman_interfaces::msg::typesupport_fastrtps_cpp::_DrillTelemetry__handle;
}

#ifdef __cplusplus
}
#endif

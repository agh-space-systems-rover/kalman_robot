// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__TRAITS_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/msg/detail/drill_telemetry__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const DrillTelemetry & msg,
  std::ostream & out)
{
  out << "{";
  // member: depth_mm
  {
    out << "depth_mm: ";
    rosidl_generator_traits::value_to_yaml(msg.depth_mm, out);
    out << ", ";
  }

  // member: rack_current
  {
    out << "rack_current: ";
    rosidl_generator_traits::value_to_yaml(msg.rack_current, out);
    out << ", ";
  }

  // member: drill_current
  {
    out << "drill_current: ";
    rosidl_generator_traits::value_to_yaml(msg.drill_current, out);
    out << ", ";
  }

  // member: flags
  {
    out << "flags: ";
    rosidl_generator_traits::value_to_yaml(msg.flags, out);
    out << ", ";
  }

  // member: upper_limit_pressed
  {
    out << "upper_limit_pressed: ";
    rosidl_generator_traits::value_to_yaml(msg.upper_limit_pressed, out);
    out << ", ";
  }

  // member: lower_limit_pressed
  {
    out << "lower_limit_pressed: ";
    rosidl_generator_traits::value_to_yaml(msg.lower_limit_pressed, out);
    out << ", ";
  }

  // member: autonomy_active
  {
    out << "autonomy_active: ";
    rosidl_generator_traits::value_to_yaml(msg.autonomy_active, out);
    out << ", ";
  }

  // member: based
  {
    out << "based: ";
    rosidl_generator_traits::value_to_yaml(msg.based, out);
    out << ", ";
  }

  // member: autonomy_state
  {
    out << "autonomy_state: ";
    rosidl_generator_traits::value_to_yaml(msg.autonomy_state, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const DrillTelemetry & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: depth_mm
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "depth_mm: ";
    rosidl_generator_traits::value_to_yaml(msg.depth_mm, out);
    out << "\n";
  }

  // member: rack_current
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rack_current: ";
    rosidl_generator_traits::value_to_yaml(msg.rack_current, out);
    out << "\n";
  }

  // member: drill_current
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "drill_current: ";
    rosidl_generator_traits::value_to_yaml(msg.drill_current, out);
    out << "\n";
  }

  // member: flags
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "flags: ";
    rosidl_generator_traits::value_to_yaml(msg.flags, out);
    out << "\n";
  }

  // member: upper_limit_pressed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "upper_limit_pressed: ";
    rosidl_generator_traits::value_to_yaml(msg.upper_limit_pressed, out);
    out << "\n";
  }

  // member: lower_limit_pressed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "lower_limit_pressed: ";
    rosidl_generator_traits::value_to_yaml(msg.lower_limit_pressed, out);
    out << "\n";
  }

  // member: autonomy_active
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "autonomy_active: ";
    rosidl_generator_traits::value_to_yaml(msg.autonomy_active, out);
    out << "\n";
  }

  // member: based
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "based: ";
    rosidl_generator_traits::value_to_yaml(msg.based, out);
    out << "\n";
  }

  // member: autonomy_state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "autonomy_state: ";
    rosidl_generator_traits::value_to_yaml(msg.autonomy_state, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const DrillTelemetry & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::msg::DrillTelemetry & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::msg::DrillTelemetry & msg)
{
  return kalman_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::msg::DrillTelemetry>()
{
  return "kalman_interfaces::msg::DrillTelemetry";
}

template<>
inline const char * name<kalman_interfaces::msg::DrillTelemetry>()
{
  return "kalman_interfaces/msg/DrillTelemetry";
}

template<>
struct has_fixed_size<kalman_interfaces::msg::DrillTelemetry>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::msg::DrillTelemetry>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::msg::DrillTelemetry>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__TRAITS_HPP_

// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:msg/WheelTemperature.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__TRAITS_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/msg/detail/wheel_temperature__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const WheelTemperature & msg,
  std::ostream & out)
{
  out << "{";
  // member: motor
  {
    out << "motor: ";
    rosidl_generator_traits::value_to_yaml(msg.motor, out);
    out << ", ";
  }

  // member: swivel
  {
    out << "swivel: ";
    rosidl_generator_traits::value_to_yaml(msg.swivel, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const WheelTemperature & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: motor
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "motor: ";
    rosidl_generator_traits::value_to_yaml(msg.motor, out);
    out << "\n";
  }

  // member: swivel
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "swivel: ";
    rosidl_generator_traits::value_to_yaml(msg.swivel, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const WheelTemperature & msg, bool use_flow_style = false)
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
  const kalman_interfaces::msg::WheelTemperature & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::msg::WheelTemperature & msg)
{
  return kalman_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::msg::WheelTemperature>()
{
  return "kalman_interfaces::msg::WheelTemperature";
}

template<>
inline const char * name<kalman_interfaces::msg::WheelTemperature>()
{
  return "kalman_interfaces/msg/WheelTemperature";
}

template<>
struct has_fixed_size<kalman_interfaces::msg::WheelTemperature>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::msg::WheelTemperature>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::msg::WheelTemperature>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__TRAITS_HPP_

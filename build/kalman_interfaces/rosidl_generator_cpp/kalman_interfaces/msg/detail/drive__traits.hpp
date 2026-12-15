// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:msg/Drive.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRIVE__TRAITS_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRIVE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/msg/detail/drive__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const Drive & msg,
  std::ostream & out)
{
  out << "{";
  // member: speed
  {
    out << "speed: ";
    rosidl_generator_traits::value_to_yaml(msg.speed, out);
    out << ", ";
  }

  // member: inv_radius
  {
    out << "inv_radius: ";
    rosidl_generator_traits::value_to_yaml(msg.inv_radius, out);
    out << ", ";
  }

  // member: sin_angle
  {
    out << "sin_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.sin_angle, out);
    out << ", ";
  }

  // member: rotation
  {
    out << "rotation: ";
    rosidl_generator_traits::value_to_yaml(msg.rotation, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Drive & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: speed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "speed: ";
    rosidl_generator_traits::value_to_yaml(msg.speed, out);
    out << "\n";
  }

  // member: inv_radius
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "inv_radius: ";
    rosidl_generator_traits::value_to_yaml(msg.inv_radius, out);
    out << "\n";
  }

  // member: sin_angle
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sin_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.sin_angle, out);
    out << "\n";
  }

  // member: rotation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rotation: ";
    rosidl_generator_traits::value_to_yaml(msg.rotation, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Drive & msg, bool use_flow_style = false)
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
  const kalman_interfaces::msg::Drive & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::msg::Drive & msg)
{
  return kalman_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::msg::Drive>()
{
  return "kalman_interfaces::msg::Drive";
}

template<>
inline const char * name<kalman_interfaces::msg::Drive>()
{
  return "kalman_interfaces/msg/Drive";
}

template<>
struct has_fixed_size<kalman_interfaces::msg::Drive>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::msg::Drive>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::msg::Drive>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRIVE__TRAITS_HPP_

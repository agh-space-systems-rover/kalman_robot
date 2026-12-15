// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:msg/ArmCompressed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__TRAITS_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/msg/detail/arm_compressed__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const ArmCompressed & msg,
  std::ostream & out)
{
  out << "{";
  // member: joints_mask
  {
    out << "joints_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.joints_mask, out);
    out << ", ";
  }

  // member: joints_data
  {
    if (msg.joints_data.size() == 0) {
      out << "joints_data: []";
    } else {
      out << "joints_data: [";
      size_t pending_items = msg.joints_data.size();
      for (auto item : msg.joints_data) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ArmCompressed & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: joints_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "joints_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.joints_mask, out);
    out << "\n";
  }

  // member: joints_data
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.joints_data.size() == 0) {
      out << "joints_data: []\n";
    } else {
      out << "joints_data:\n";
      for (auto item : msg.joints_data) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ArmCompressed & msg, bool use_flow_style = false)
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
  const kalman_interfaces::msg::ArmCompressed & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::msg::ArmCompressed & msg)
{
  return kalman_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::msg::ArmCompressed>()
{
  return "kalman_interfaces::msg::ArmCompressed";
}

template<>
inline const char * name<kalman_interfaces::msg::ArmCompressed>()
{
  return "kalman_interfaces/msg/ArmCompressed";
}

template<>
struct has_fixed_size<kalman_interfaces::msg::ArmCompressed>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<kalman_interfaces::msg::ArmCompressed>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<kalman_interfaces::msg::ArmCompressed>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__TRAITS_HPP_

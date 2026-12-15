// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:srv/SetUeuosState.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SET_UEUOS_STATE__TRAITS_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__SET_UEUOS_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/srv/detail/set_ueuos_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const SetUeuosState_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: state
  {
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SetUeuosState_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SetUeuosState_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::srv::SetUeuosState_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::srv::SetUeuosState_Request & msg)
{
  return kalman_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::srv::SetUeuosState_Request>()
{
  return "kalman_interfaces::srv::SetUeuosState_Request";
}

template<>
inline const char * name<kalman_interfaces::srv::SetUeuosState_Request>()
{
  return "kalman_interfaces/srv/SetUeuosState_Request";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::SetUeuosState_Request>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::srv::SetUeuosState_Request>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::srv::SetUeuosState_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace kalman_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const SetUeuosState_Response & msg,
  std::ostream & out)
{
  (void)msg;
  out << "null";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SetUeuosState_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  (void)msg;
  (void)indentation;
  out << "null\n";
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SetUeuosState_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::srv::SetUeuosState_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::srv::SetUeuosState_Response & msg)
{
  return kalman_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::srv::SetUeuosState_Response>()
{
  return "kalman_interfaces::srv::SetUeuosState_Response";
}

template<>
inline const char * name<kalman_interfaces::srv::SetUeuosState_Response>()
{
  return "kalman_interfaces/srv/SetUeuosState_Response";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::SetUeuosState_Response>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::srv::SetUeuosState_Response>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::srv::SetUeuosState_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<kalman_interfaces::srv::SetUeuosState>()
{
  return "kalman_interfaces::srv::SetUeuosState";
}

template<>
inline const char * name<kalman_interfaces::srv::SetUeuosState>()
{
  return "kalman_interfaces/srv/SetUeuosState";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::SetUeuosState>
  : std::integral_constant<
    bool,
    has_fixed_size<kalman_interfaces::srv::SetUeuosState_Request>::value &&
    has_fixed_size<kalman_interfaces::srv::SetUeuosState_Response>::value
  >
{
};

template<>
struct has_bounded_size<kalman_interfaces::srv::SetUeuosState>
  : std::integral_constant<
    bool,
    has_bounded_size<kalman_interfaces::srv::SetUeuosState_Request>::value &&
    has_bounded_size<kalman_interfaces::srv::SetUeuosState_Response>::value
  >
{
};

template<>
struct is_service<kalman_interfaces::srv::SetUeuosState>
  : std::true_type
{
};

template<>
struct is_service_request<kalman_interfaces::srv::SetUeuosState_Request>
  : std::true_type
{
};

template<>
struct is_service_response<kalman_interfaces::srv::SetUeuosState_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SET_UEUOS_STATE__TRAITS_HPP_

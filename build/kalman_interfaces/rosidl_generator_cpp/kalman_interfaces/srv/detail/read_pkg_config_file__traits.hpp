// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__TRAITS_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/srv/detail/read_pkg_config_file__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace kalman_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const ReadPkgConfigFile_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: pkg
  {
    out << "pkg: ";
    rosidl_generator_traits::value_to_yaml(msg.pkg, out);
    out << ", ";
  }

  // member: path
  {
    out << "path: ";
    rosidl_generator_traits::value_to_yaml(msg.path, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ReadPkgConfigFile_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: pkg
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pkg: ";
    rosidl_generator_traits::value_to_yaml(msg.pkg, out);
    out << "\n";
  }

  // member: path
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "path: ";
    rosidl_generator_traits::value_to_yaml(msg.path, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ReadPkgConfigFile_Request & msg, bool use_flow_style = false)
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
  const kalman_interfaces::srv::ReadPkgConfigFile_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::srv::ReadPkgConfigFile_Request & msg)
{
  return kalman_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::srv::ReadPkgConfigFile_Request>()
{
  return "kalman_interfaces::srv::ReadPkgConfigFile_Request";
}

template<>
inline const char * name<kalman_interfaces::srv::ReadPkgConfigFile_Request>()
{
  return "kalman_interfaces/srv/ReadPkgConfigFile_Request";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::ReadPkgConfigFile_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<kalman_interfaces::srv::ReadPkgConfigFile_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<kalman_interfaces::srv::ReadPkgConfigFile_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace kalman_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const ReadPkgConfigFile_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: content
  {
    out << "content: ";
    rosidl_generator_traits::value_to_yaml(msg.content, out);
    out << ", ";
  }

  // member: success
  {
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ReadPkgConfigFile_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: content
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "content: ";
    rosidl_generator_traits::value_to_yaml(msg.content, out);
    out << "\n";
  }

  // member: success
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ReadPkgConfigFile_Response & msg, bool use_flow_style = false)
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
  const kalman_interfaces::srv::ReadPkgConfigFile_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::srv::ReadPkgConfigFile_Response & msg)
{
  return kalman_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::srv::ReadPkgConfigFile_Response>()
{
  return "kalman_interfaces::srv::ReadPkgConfigFile_Response";
}

template<>
inline const char * name<kalman_interfaces::srv::ReadPkgConfigFile_Response>()
{
  return "kalman_interfaces/srv/ReadPkgConfigFile_Response";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::ReadPkgConfigFile_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<kalman_interfaces::srv::ReadPkgConfigFile_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<kalman_interfaces::srv::ReadPkgConfigFile_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<kalman_interfaces::srv::ReadPkgConfigFile>()
{
  return "kalman_interfaces::srv::ReadPkgConfigFile";
}

template<>
inline const char * name<kalman_interfaces::srv::ReadPkgConfigFile>()
{
  return "kalman_interfaces/srv/ReadPkgConfigFile";
}

template<>
struct has_fixed_size<kalman_interfaces::srv::ReadPkgConfigFile>
  : std::integral_constant<
    bool,
    has_fixed_size<kalman_interfaces::srv::ReadPkgConfigFile_Request>::value &&
    has_fixed_size<kalman_interfaces::srv::ReadPkgConfigFile_Response>::value
  >
{
};

template<>
struct has_bounded_size<kalman_interfaces::srv::ReadPkgConfigFile>
  : std::integral_constant<
    bool,
    has_bounded_size<kalman_interfaces::srv::ReadPkgConfigFile_Request>::value &&
    has_bounded_size<kalman_interfaces::srv::ReadPkgConfigFile_Response>::value
  >
{
};

template<>
struct is_service<kalman_interfaces::srv::ReadPkgConfigFile>
  : std::true_type
{
};

template<>
struct is_service_request<kalman_interfaces::srv::ReadPkgConfigFile_Request>
  : std::true_type
{
};

template<>
struct is_service_response<kalman_interfaces::srv::ReadPkgConfigFile_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__TRAITS_HPP_

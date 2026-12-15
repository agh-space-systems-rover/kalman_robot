// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from kalman_interfaces:action/SupervisorGpsArUcoSearch.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__TRAITS_HPP_
#define KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'initial_location'
#include "geographic_msgs/msg/detail/geo_point__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_Goal & msg,
  std::ostream & out)
{
  out << "{";
  // member: initial_location
  {
    out << "initial_location: ";
    to_flow_style_yaml(msg.initial_location, out);
    out << ", ";
  }

  // member: marker_id
  {
    out << "marker_id: ";
    rosidl_generator_traits::value_to_yaml(msg.marker_id, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_Goal & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: initial_location
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "initial_location:\n";
    to_block_style_yaml(msg.initial_location, out, indentation + 2);
  }

  // member: marker_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "marker_id: ";
    rosidl_generator_traits::value_to_yaml(msg.marker_id, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_Goal & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_Goal";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>
  : std::integral_constant<bool, has_fixed_size<geographic_msgs::msg::GeoPoint>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>
  : std::integral_constant<bool, has_bounded_size<geographic_msgs::msg::GeoPoint>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_Result & msg,
  std::ostream & out)
{
  (void)msg;
  out << "null";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_Result & msg,
  std::ostream & out, size_t indentation = 0)
{
  (void)msg;
  (void)indentation;
  out << "null\n";
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_Result & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_Result & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_Result & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_Result";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_Result";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'marker_location'
// already included above
// #include "geographic_msgs/msg/detail/geo_point__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_Feedback & msg,
  std::ostream & out)
{
  out << "{";
  // member: state
  {
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << ", ";
  }

  // member: marker_found
  {
    out << "marker_found: ";
    rosidl_generator_traits::value_to_yaml(msg.marker_found, out);
    out << ", ";
  }

  // member: marker_location
  {
    out << "marker_location: ";
    to_flow_style_yaml(msg.marker_location, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_Feedback & msg,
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

  // member: marker_found
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "marker_found: ";
    rosidl_generator_traits::value_to_yaml(msg.marker_found, out);
    out << "\n";
  }

  // member: marker_location
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "marker_location:\n";
    to_block_style_yaml(msg.marker_location, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_Feedback & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_Feedback";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
#include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"
// Member 'goal'
#include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_SendGoal_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
    out << ", ";
  }

  // member: goal
  {
    out << "goal: ";
    to_flow_style_yaml(msg.goal, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_SendGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }

  // member: goal
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal:\n";
    to_block_style_yaml(msg.goal, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_SendGoal_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_SendGoal_Request";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>
  : std::integral_constant<bool, has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>::value && has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>
  : std::integral_constant<bool, has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>::value && has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_SendGoal_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: accepted
  {
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << ", ";
  }

  // member: stamp
  {
    out << "stamp: ";
    to_flow_style_yaml(msg.stamp, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_SendGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: accepted
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << "\n";
  }

  // member: stamp
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stamp:\n";
    to_block_style_yaml(msg.stamp, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_SendGoal_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_SendGoal_Response";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>
  : std::integral_constant<bool, has_fixed_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>
  : std::integral_constant<bool, has_bounded_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_SendGoal";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>
  : std::integral_constant<
    bool,
    has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>::value &&
    has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>::value
  >
{
};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>
  : std::integral_constant<
    bool,
    has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>::value &&
    has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>::value
  >
{
};

template<>
struct is_service<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal>
  : std::true_type
{
};

template<>
struct is_service_request<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Request>
  : std::true_type
{
};

template<>
struct is_service_response<kalman_interfaces::action::SupervisorGpsArUcoSearch_SendGoal_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_GetResult_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_GetResult_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_GetResult_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_GetResult_Request";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>
  : std::integral_constant<bool, has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>
  : std::integral_constant<bool, has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'result'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_GetResult_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: status
  {
    out << "status: ";
    rosidl_generator_traits::value_to_yaml(msg.status, out);
    out << ", ";
  }

  // member: result
  {
    out << "result: ";
    to_flow_style_yaml(msg.result, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_GetResult_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: status
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "status: ";
    rosidl_generator_traits::value_to_yaml(msg.status, out);
    out << "\n";
  }

  // member: result
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "result:\n";
    to_block_style_yaml(msg.result, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_GetResult_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_GetResult_Response";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>
  : std::integral_constant<bool, has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>
  : std::integral_constant<bool, has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_GetResult";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>
  : std::integral_constant<
    bool,
    has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>::value &&
    has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>::value
  >
{
};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>
  : std::integral_constant<
    bool,
    has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>::value &&
    has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>::value
  >
{
};

template<>
struct is_service<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult>
  : std::true_type
{
};

template<>
struct is_service_request<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Request>
  : std::true_type
{
};

template<>
struct is_service_response<kalman_interfaces::action::SupervisorGpsArUcoSearch_GetResult_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'goal_id'
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__traits.hpp"
// Member 'feedback'
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__traits.hpp"

namespace kalman_interfaces
{

namespace action
{

inline void to_flow_style_yaml(
  const SupervisorGpsArUcoSearch_FeedbackMessage & msg,
  std::ostream & out)
{
  out << "{";
  // member: goal_id
  {
    out << "goal_id: ";
    to_flow_style_yaml(msg.goal_id, out);
    out << ", ";
  }

  // member: feedback
  {
    out << "feedback: ";
    to_flow_style_yaml(msg.feedback, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SupervisorGpsArUcoSearch_FeedbackMessage & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: goal_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "goal_id:\n";
    to_block_style_yaml(msg.goal_id, out, indentation + 2);
  }

  // member: feedback
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "feedback:\n";
    to_block_style_yaml(msg.feedback, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SupervisorGpsArUcoSearch_FeedbackMessage & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use kalman_interfaces::action::to_block_style_yaml() instead")]]
inline void to_yaml(
  const kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage & msg,
  std::ostream & out, size_t indentation = 0)
{
  kalman_interfaces::action::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use kalman_interfaces::action::to_yaml() instead")]]
inline std::string to_yaml(const kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage & msg)
{
  return kalman_interfaces::action::to_yaml(msg);
}

template<>
inline const char * data_type<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>()
{
  return "kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage";
}

template<>
inline const char * name<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>()
{
  return "kalman_interfaces/action/SupervisorGpsArUcoSearch_FeedbackMessage";
}

template<>
struct has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>
  : std::integral_constant<bool, has_fixed_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>::value && has_fixed_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>
  : std::integral_constant<bool, has_bounded_size<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>::value && has_bounded_size<unique_identifier_msgs::msg::UUID>::value> {};

template<>
struct is_message<kalman_interfaces::action::SupervisorGpsArUcoSearch_FeedbackMessage>
  : std::true_type {};

}  // namespace rosidl_generator_traits


namespace rosidl_generator_traits
{

template<>
struct is_action<kalman_interfaces::action::SupervisorGpsArUcoSearch>
  : std::true_type
{
};

template<>
struct is_action_goal<kalman_interfaces::action::SupervisorGpsArUcoSearch_Goal>
  : std::true_type
{
};

template<>
struct is_action_result<kalman_interfaces::action::SupervisorGpsArUcoSearch_Result>
  : std::true_type
{
};

template<>
struct is_action_feedback<kalman_interfaces::action::SupervisorGpsArUcoSearch_Feedback>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits


#endif  // KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__TRAITS_HPP_

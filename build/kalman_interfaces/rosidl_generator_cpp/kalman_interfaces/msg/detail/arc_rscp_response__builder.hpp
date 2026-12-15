// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArcRscpResponse.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arc_rscp_response__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArcRscpResponse_state_of_charge
{
public:
  explicit Init_ArcRscpResponse_state_of_charge(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArcRscpResponse state_of_charge(::kalman_interfaces::msg::ArcRscpResponse::_state_of_charge_type arg)
  {
    msg_.state_of_charge = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_current
{
public:
  explicit Init_ArcRscpResponse_current(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_state_of_charge current(::kalman_interfaces::msg::ArcRscpResponse::_current_type arg)
  {
    msg_.current = std::move(arg);
    return Init_ArcRscpResponse_state_of_charge(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_voltage
{
public:
  explicit Init_ArcRscpResponse_voltage(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_current voltage(::kalman_interfaces::msg::ArcRscpResponse::_voltage_type arg)
  {
    msg_.voltage = std::move(arg);
    return Init_ArcRscpResponse_current(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_heading
{
public:
  explicit Init_ArcRscpResponse_heading(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_voltage heading(::kalman_interfaces::msg::ArcRscpResponse::_heading_type arg)
  {
    msg_.heading = std::move(arg);
    return Init_ArcRscpResponse_voltage(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_rover_state
{
public:
  explicit Init_ArcRscpResponse_rover_state(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_heading rover_state(::kalman_interfaces::msg::ArcRscpResponse::_rover_state_type arg)
  {
    msg_.rover_state = std::move(arg);
    return Init_ArcRscpResponse_heading(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_message
{
public:
  explicit Init_ArcRscpResponse_message(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_rover_state message(::kalman_interfaces::msg::ArcRscpResponse::_message_type arg)
  {
    msg_.message = std::move(arg);
    return Init_ArcRscpResponse_rover_state(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_distance
{
public:
  explicit Init_ArcRscpResponse_distance(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_message distance(::kalman_interfaces::msg::ArcRscpResponse::_distance_type arg)
  {
    msg_.distance = std::move(arg);
    return Init_ArcRscpResponse_message(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_altitude
{
public:
  explicit Init_ArcRscpResponse_altitude(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_distance altitude(::kalman_interfaces::msg::ArcRscpResponse::_altitude_type arg)
  {
    msg_.altitude = std::move(arg);
    return Init_ArcRscpResponse_distance(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_longitude
{
public:
  explicit Init_ArcRscpResponse_longitude(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_altitude longitude(::kalman_interfaces::msg::ArcRscpResponse::_longitude_type arg)
  {
    msg_.longitude = std::move(arg);
    return Init_ArcRscpResponse_altitude(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_latitude
{
public:
  explicit Init_ArcRscpResponse_latitude(::kalman_interfaces::msg::ArcRscpResponse & msg)
  : msg_(msg)
  {}
  Init_ArcRscpResponse_longitude latitude(::kalman_interfaces::msg::ArcRscpResponse::_latitude_type arg)
  {
    msg_.latitude = std::move(arg);
    return Init_ArcRscpResponse_longitude(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

class Init_ArcRscpResponse_type
{
public:
  Init_ArcRscpResponse_type()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArcRscpResponse_latitude type(::kalman_interfaces::msg::ArcRscpResponse::_type_type arg)
  {
    msg_.type = std::move(arg);
    return Init_ArcRscpResponse_latitude(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpResponse msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArcRscpResponse>()
{
  return kalman_interfaces::msg::builder::Init_ArcRscpResponse_type();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__BUILDER_HPP_

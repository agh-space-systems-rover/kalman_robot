// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArcRscpRequest.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arc_rscp_request__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArcRscpRequest_radius
{
public:
  explicit Init_ArcRscpRequest_radius(::kalman_interfaces::msg::ArcRscpRequest & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArcRscpRequest radius(::kalman_interfaces::msg::ArcRscpRequest::_radius_type arg)
  {
    msg_.radius = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

class Init_ArcRscpRequest_longitude
{
public:
  explicit Init_ArcRscpRequest_longitude(::kalman_interfaces::msg::ArcRscpRequest & msg)
  : msg_(msg)
  {}
  Init_ArcRscpRequest_radius longitude(::kalman_interfaces::msg::ArcRscpRequest::_longitude_type arg)
  {
    msg_.longitude = std::move(arg);
    return Init_ArcRscpRequest_radius(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

class Init_ArcRscpRequest_latitude
{
public:
  explicit Init_ArcRscpRequest_latitude(::kalman_interfaces::msg::ArcRscpRequest & msg)
  : msg_(msg)
  {}
  Init_ArcRscpRequest_longitude latitude(::kalman_interfaces::msg::ArcRscpRequest::_latitude_type arg)
  {
    msg_.latitude = std::move(arg);
    return Init_ArcRscpRequest_longitude(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

class Init_ArcRscpRequest_stage
{
public:
  explicit Init_ArcRscpRequest_stage(::kalman_interfaces::msg::ArcRscpRequest & msg)
  : msg_(msg)
  {}
  Init_ArcRscpRequest_latitude stage(::kalman_interfaces::msg::ArcRscpRequest::_stage_type arg)
  {
    msg_.stage = std::move(arg);
    return Init_ArcRscpRequest_latitude(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

class Init_ArcRscpRequest_arm
{
public:
  explicit Init_ArcRscpRequest_arm(::kalman_interfaces::msg::ArcRscpRequest & msg)
  : msg_(msg)
  {}
  Init_ArcRscpRequest_stage arm(::kalman_interfaces::msg::ArcRscpRequest::_arm_type arg)
  {
    msg_.arm = std::move(arg);
    return Init_ArcRscpRequest_stage(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

class Init_ArcRscpRequest_type
{
public:
  Init_ArcRscpRequest_type()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArcRscpRequest_arm type(::kalman_interfaces::msg::ArcRscpRequest::_type_type arg)
  {
    msg_.type = std::move(arg);
    return Init_ArcRscpRequest_arm(msg_);
  }

private:
  ::kalman_interfaces::msg::ArcRscpRequest msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArcRscpRequest>()
{
  return kalman_interfaces::msg::builder::Init_ArcRscpRequest_type();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__BUILDER_HPP_

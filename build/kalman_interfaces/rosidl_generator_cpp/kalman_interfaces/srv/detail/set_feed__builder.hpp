// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:srv/SetFeed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__BUILDER_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/srv/detail/set_feed__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace srv
{

namespace builder
{

class Init_SetFeed_Request_power
{
public:
  explicit Init_SetFeed_Request_power(::kalman_interfaces::srv::SetFeed_Request & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::srv::SetFeed_Request power(::kalman_interfaces::srv::SetFeed_Request::_power_type arg)
  {
    msg_.power = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::srv::SetFeed_Request msg_;
};

class Init_SetFeed_Request_channel
{
public:
  explicit Init_SetFeed_Request_channel(::kalman_interfaces::srv::SetFeed_Request & msg)
  : msg_(msg)
  {}
  Init_SetFeed_Request_power channel(::kalman_interfaces::srv::SetFeed_Request::_channel_type arg)
  {
    msg_.channel = std::move(arg);
    return Init_SetFeed_Request_power(msg_);
  }

private:
  ::kalman_interfaces::srv::SetFeed_Request msg_;
};

class Init_SetFeed_Request_camera
{
public:
  explicit Init_SetFeed_Request_camera(::kalman_interfaces::srv::SetFeed_Request & msg)
  : msg_(msg)
  {}
  Init_SetFeed_Request_channel camera(::kalman_interfaces::srv::SetFeed_Request::_camera_type arg)
  {
    msg_.camera = std::move(arg);
    return Init_SetFeed_Request_channel(msg_);
  }

private:
  ::kalman_interfaces::srv::SetFeed_Request msg_;
};

class Init_SetFeed_Request_feed
{
public:
  Init_SetFeed_Request_feed()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetFeed_Request_camera feed(::kalman_interfaces::srv::SetFeed_Request::_feed_type arg)
  {
    msg_.feed = std::move(arg);
    return Init_SetFeed_Request_camera(msg_);
  }

private:
  ::kalman_interfaces::srv::SetFeed_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::srv::SetFeed_Request>()
{
  return kalman_interfaces::srv::builder::Init_SetFeed_Request_feed();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace srv
{


}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::srv::SetFeed_Response>()
{
  return ::kalman_interfaces::srv::SetFeed_Response(rosidl_runtime_cpp::MessageInitialization::ZERO);
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SET_FEED__BUILDER_HPP_

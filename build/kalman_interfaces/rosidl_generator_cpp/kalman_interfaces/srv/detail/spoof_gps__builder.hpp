// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:srv/SpoofGps.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__BUILDER_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/srv/detail/spoof_gps__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace srv
{

namespace builder
{

class Init_SpoofGps_Request_location
{
public:
  Init_SpoofGps_Request_location()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::srv::SpoofGps_Request location(::kalman_interfaces::srv::SpoofGps_Request::_location_type arg)
  {
    msg_.location = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::srv::SpoofGps_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::srv::SpoofGps_Request>()
{
  return kalman_interfaces::srv::builder::Init_SpoofGps_Request_location();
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
auto build<::kalman_interfaces::srv::SpoofGps_Response>()
{
  return ::kalman_interfaces::srv::SpoofGps_Response(rosidl_runtime_cpp::MessageInitialization::ZERO);
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__BUILDER_HPP_

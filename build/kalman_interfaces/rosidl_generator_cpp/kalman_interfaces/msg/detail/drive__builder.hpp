// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/Drive.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRIVE__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRIVE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/drive__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_Drive_rotation
{
public:
  explicit Init_Drive_rotation(::kalman_interfaces::msg::Drive & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::Drive rotation(::kalman_interfaces::msg::Drive::_rotation_type arg)
  {
    msg_.rotation = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::Drive msg_;
};

class Init_Drive_sin_angle
{
public:
  explicit Init_Drive_sin_angle(::kalman_interfaces::msg::Drive & msg)
  : msg_(msg)
  {}
  Init_Drive_rotation sin_angle(::kalman_interfaces::msg::Drive::_sin_angle_type arg)
  {
    msg_.sin_angle = std::move(arg);
    return Init_Drive_rotation(msg_);
  }

private:
  ::kalman_interfaces::msg::Drive msg_;
};

class Init_Drive_inv_radius
{
public:
  explicit Init_Drive_inv_radius(::kalman_interfaces::msg::Drive & msg)
  : msg_(msg)
  {}
  Init_Drive_sin_angle inv_radius(::kalman_interfaces::msg::Drive::_inv_radius_type arg)
  {
    msg_.inv_radius = std::move(arg);
    return Init_Drive_sin_angle(msg_);
  }

private:
  ::kalman_interfaces::msg::Drive msg_;
};

class Init_Drive_speed
{
public:
  Init_Drive_speed()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Drive_inv_radius speed(::kalman_interfaces::msg::Drive::_speed_type arg)
  {
    msg_.speed = std::move(arg);
    return Init_Drive_inv_radius(msg_);
  }

private:
  ::kalman_interfaces::msg::Drive msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::Drive>()
{
  return kalman_interfaces::msg::builder::Init_Drive_speed();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRIVE__BUILDER_HPP_

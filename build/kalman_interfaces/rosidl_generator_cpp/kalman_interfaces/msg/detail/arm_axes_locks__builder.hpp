// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmAxesLocks.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_axes_locks__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmAxesLocks_yaw
{
public:
  explicit Init_ArmAxesLocks_yaw(::kalman_interfaces::msg::ArmAxesLocks & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArmAxesLocks yaw(::kalman_interfaces::msg::ArmAxesLocks::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

class Init_ArmAxesLocks_pitch
{
public:
  explicit Init_ArmAxesLocks_pitch(::kalman_interfaces::msg::ArmAxesLocks & msg)
  : msg_(msg)
  {}
  Init_ArmAxesLocks_yaw pitch(::kalman_interfaces::msg::ArmAxesLocks::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_ArmAxesLocks_yaw(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

class Init_ArmAxesLocks_roll
{
public:
  explicit Init_ArmAxesLocks_roll(::kalman_interfaces::msg::ArmAxesLocks & msg)
  : msg_(msg)
  {}
  Init_ArmAxesLocks_pitch roll(::kalman_interfaces::msg::ArmAxesLocks::_roll_type arg)
  {
    msg_.roll = std::move(arg);
    return Init_ArmAxesLocks_pitch(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

class Init_ArmAxesLocks_z
{
public:
  explicit Init_ArmAxesLocks_z(::kalman_interfaces::msg::ArmAxesLocks & msg)
  : msg_(msg)
  {}
  Init_ArmAxesLocks_roll z(::kalman_interfaces::msg::ArmAxesLocks::_z_type arg)
  {
    msg_.z = std::move(arg);
    return Init_ArmAxesLocks_roll(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

class Init_ArmAxesLocks_y
{
public:
  explicit Init_ArmAxesLocks_y(::kalman_interfaces::msg::ArmAxesLocks & msg)
  : msg_(msg)
  {}
  Init_ArmAxesLocks_z y(::kalman_interfaces::msg::ArmAxesLocks::_y_type arg)
  {
    msg_.y = std::move(arg);
    return Init_ArmAxesLocks_z(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

class Init_ArmAxesLocks_x
{
public:
  Init_ArmAxesLocks_x()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmAxesLocks_y x(::kalman_interfaces::msg::ArmAxesLocks::_x_type arg)
  {
    msg_.x = std::move(arg);
    return Init_ArmAxesLocks_y(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmAxesLocks msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmAxesLocks>()
{
  return kalman_interfaces::msg::builder::Init_ArmAxesLocks_x();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_AXES_LOCKS__BUILDER_HPP_

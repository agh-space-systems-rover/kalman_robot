// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmValues.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_values__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmValues_jaw
{
public:
  explicit Init_ArmValues_jaw(::kalman_interfaces::msg::ArmValues & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArmValues jaw(::kalman_interfaces::msg::ArmValues::_jaw_type arg)
  {
    msg_.jaw = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmValues msg_;
};

class Init_ArmValues_joints
{
public:
  explicit Init_ArmValues_joints(::kalman_interfaces::msg::ArmValues & msg)
  : msg_(msg)
  {}
  Init_ArmValues_jaw joints(::kalman_interfaces::msg::ArmValues::_joints_type arg)
  {
    msg_.joints = std::move(arg);
    return Init_ArmValues_jaw(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmValues msg_;
};

class Init_ArmValues_header
{
public:
  Init_ArmValues_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmValues_joints header(::kalman_interfaces::msg::ArmValues::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ArmValues_joints(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmValues msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmValues>()
{
  return kalman_interfaces::msg::builder::Init_ArmValues_header();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__BUILDER_HPP_

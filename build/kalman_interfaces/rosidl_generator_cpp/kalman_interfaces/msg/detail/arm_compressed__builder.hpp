// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmCompressed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_compressed__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmCompressed_joints_data
{
public:
  explicit Init_ArmCompressed_joints_data(::kalman_interfaces::msg::ArmCompressed & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArmCompressed joints_data(::kalman_interfaces::msg::ArmCompressed::_joints_data_type arg)
  {
    msg_.joints_data = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmCompressed msg_;
};

class Init_ArmCompressed_joints_mask
{
public:
  Init_ArmCompressed_joints_mask()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmCompressed_joints_data joints_mask(::kalman_interfaces::msg::ArmCompressed::_joints_mask_type arg)
  {
    msg_.joints_mask = std::move(arg);
    return Init_ArmCompressed_joints_data(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmCompressed msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmCompressed>()
{
  return kalman_interfaces::msg::builder::Init_ArmCompressed_joints_mask();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__BUILDER_HPP_

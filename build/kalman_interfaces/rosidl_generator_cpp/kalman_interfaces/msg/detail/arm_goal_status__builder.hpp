// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmGoalStatus.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_goal_status__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmGoalStatus_status
{
public:
  Init_ArmGoalStatus_status()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::msg::ArmGoalStatus status(::kalman_interfaces::msg::ArmGoalStatus::_status_type arg)
  {
    msg_.status = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmGoalStatus msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmGoalStatus>()
{
  return kalman_interfaces::msg::builder::Init_ArmGoalStatus_status();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_GOAL_STATUS__BUILDER_HPP_

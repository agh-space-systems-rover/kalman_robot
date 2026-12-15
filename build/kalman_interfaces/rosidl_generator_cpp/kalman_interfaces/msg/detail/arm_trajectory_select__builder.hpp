// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmTrajectorySelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_trajectory_select__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmTrajectorySelect_trajectory_id
{
public:
  Init_ArmTrajectorySelect_trajectory_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::msg::ArmTrajectorySelect trajectory_id(::kalman_interfaces::msg::ArmTrajectorySelect::_trajectory_id_type arg)
  {
    msg_.trajectory_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmTrajectorySelect msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmTrajectorySelect>()
{
  return kalman_interfaces::msg::builder::Init_ArmTrajectorySelect_trajectory_id();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__BUILDER_HPP_

// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmPoseSelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_pose_select__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmPoseSelect_pose_id
{
public:
  Init_ArmPoseSelect_pose_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::msg::ArmPoseSelect pose_id(::kalman_interfaces::msg::ArmPoseSelect::_pose_id_type arg)
  {
    msg_.pose_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmPoseSelect msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmPoseSelect>()
{
  return kalman_interfaces::msg::builder::Init_ArmPoseSelect_pose_id();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__BUILDER_HPP_

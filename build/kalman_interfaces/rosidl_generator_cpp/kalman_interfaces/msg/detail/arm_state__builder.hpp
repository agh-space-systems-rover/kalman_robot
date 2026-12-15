// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmState.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmState_collision_velocity_factor
{
public:
  explicit Init_ArmState_collision_velocity_factor(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArmState collision_velocity_factor(::kalman_interfaces::msg::ArmState::_collision_velocity_factor_type arg)
  {
    msg_.collision_velocity_factor = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_gripper_moving_joint
{
public:
  explicit Init_ArmState_gripper_moving_joint(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_collision_velocity_factor gripper_moving_joint(::kalman_interfaces::msg::ArmState::_gripper_moving_joint_type arg)
  {
    msg_.gripper_moving_joint = std::move(arg);
    return Init_ArmState_collision_velocity_factor(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_6
{
public:
  explicit Init_ArmState_joint_6(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_gripper_moving_joint joint_6(::kalman_interfaces::msg::ArmState::_joint_6_type arg)
  {
    msg_.joint_6 = std::move(arg);
    return Init_ArmState_gripper_moving_joint(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_5
{
public:
  explicit Init_ArmState_joint_5(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_joint_6 joint_5(::kalman_interfaces::msg::ArmState::_joint_5_type arg)
  {
    msg_.joint_5 = std::move(arg);
    return Init_ArmState_joint_6(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_4
{
public:
  explicit Init_ArmState_joint_4(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_joint_5 joint_4(::kalman_interfaces::msg::ArmState::_joint_4_type arg)
  {
    msg_.joint_4 = std::move(arg);
    return Init_ArmState_joint_5(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_3
{
public:
  explicit Init_ArmState_joint_3(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_joint_4 joint_3(::kalman_interfaces::msg::ArmState::_joint_3_type arg)
  {
    msg_.joint_3 = std::move(arg);
    return Init_ArmState_joint_4(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_2
{
public:
  explicit Init_ArmState_joint_2(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_joint_3 joint_2(::kalman_interfaces::msg::ArmState::_joint_2_type arg)
  {
    msg_.joint_2 = std::move(arg);
    return Init_ArmState_joint_3(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_joint_1
{
public:
  explicit Init_ArmState_joint_1(::kalman_interfaces::msg::ArmState & msg)
  : msg_(msg)
  {}
  Init_ArmState_joint_2 joint_1(::kalman_interfaces::msg::ArmState::_joint_1_type arg)
  {
    msg_.joint_1 = std::move(arg);
    return Init_ArmState_joint_2(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

class Init_ArmState_servo_status
{
public:
  Init_ArmState_servo_status()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmState_joint_1 servo_status(::kalman_interfaces::msg::ArmState::_servo_status_type arg)
  {
    msg_.servo_status = std::move(arg);
    return Init_ArmState_joint_1(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmState>()
{
  return kalman_interfaces::msg::builder::Init_ArmState_servo_status();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_STATE__BUILDER_HPP_

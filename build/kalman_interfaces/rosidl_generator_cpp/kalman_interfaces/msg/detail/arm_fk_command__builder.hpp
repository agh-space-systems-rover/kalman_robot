// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/ArmFkCommand.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/arm_fk_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_ArmFkCommand_joint_6
{
public:
  explicit Init_ArmFkCommand_joint_6(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::ArmFkCommand joint_6(::kalman_interfaces::msg::ArmFkCommand::_joint_6_type arg)
  {
    msg_.joint_6 = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_joint_5
{
public:
  explicit Init_ArmFkCommand_joint_5(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  Init_ArmFkCommand_joint_6 joint_5(::kalman_interfaces::msg::ArmFkCommand::_joint_5_type arg)
  {
    msg_.joint_5 = std::move(arg);
    return Init_ArmFkCommand_joint_6(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_joint_4
{
public:
  explicit Init_ArmFkCommand_joint_4(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  Init_ArmFkCommand_joint_5 joint_4(::kalman_interfaces::msg::ArmFkCommand::_joint_4_type arg)
  {
    msg_.joint_4 = std::move(arg);
    return Init_ArmFkCommand_joint_5(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_joint_3
{
public:
  explicit Init_ArmFkCommand_joint_3(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  Init_ArmFkCommand_joint_4 joint_3(::kalman_interfaces::msg::ArmFkCommand::_joint_3_type arg)
  {
    msg_.joint_3 = std::move(arg);
    return Init_ArmFkCommand_joint_4(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_joint_2
{
public:
  explicit Init_ArmFkCommand_joint_2(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  Init_ArmFkCommand_joint_3 joint_2(::kalman_interfaces::msg::ArmFkCommand::_joint_2_type arg)
  {
    msg_.joint_2 = std::move(arg);
    return Init_ArmFkCommand_joint_3(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_joint_1
{
public:
  explicit Init_ArmFkCommand_joint_1(::kalman_interfaces::msg::ArmFkCommand & msg)
  : msg_(msg)
  {}
  Init_ArmFkCommand_joint_2 joint_1(::kalman_interfaces::msg::ArmFkCommand::_joint_1_type arg)
  {
    msg_.joint_1 = std::move(arg);
    return Init_ArmFkCommand_joint_2(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

class Init_ArmFkCommand_gripper
{
public:
  Init_ArmFkCommand_gripper()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmFkCommand_joint_1 gripper(::kalman_interfaces::msg::ArmFkCommand::_gripper_type arg)
  {
    msg_.gripper = std::move(arg);
    return Init_ArmFkCommand_joint_1(msg_);
  }

private:
  ::kalman_interfaces::msg::ArmFkCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::ArmFkCommand>()
{
  return kalman_interfaces::msg::builder::Init_ArmFkCommand_gripper();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__BUILDER_HPP_

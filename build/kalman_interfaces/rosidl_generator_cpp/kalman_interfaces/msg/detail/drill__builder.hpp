// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/Drill.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/drill__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_Drill_drill
{
public:
  explicit Init_Drill_drill(::kalman_interfaces::msg::Drill & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::Drill drill(::kalman_interfaces::msg::Drill::_drill_type arg)
  {
    msg_.drill = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::Drill msg_;
};

class Init_Drill_rack
{
public:
  Init_Drill_rack()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Drill_drill rack(::kalman_interfaces::msg::Drill::_rack_type arg)
  {
    msg_.rack = std::move(arg);
    return Init_Drill_drill(msg_);
  }

private:
  ::kalman_interfaces::msg::Drill msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::Drill>()
{
  return kalman_interfaces::msg::builder::Init_Drill_rack();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL__BUILDER_HPP_

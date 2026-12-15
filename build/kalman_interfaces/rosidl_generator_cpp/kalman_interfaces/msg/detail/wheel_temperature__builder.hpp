// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/WheelTemperature.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/wheel_temperature__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_WheelTemperature_swivel
{
public:
  explicit Init_WheelTemperature_swivel(::kalman_interfaces::msg::WheelTemperature & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::WheelTemperature swivel(::kalman_interfaces::msg::WheelTemperature::_swivel_type arg)
  {
    msg_.swivel = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::WheelTemperature msg_;
};

class Init_WheelTemperature_motor
{
public:
  Init_WheelTemperature_motor()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_WheelTemperature_swivel motor(::kalman_interfaces::msg::WheelTemperature::_motor_type arg)
  {
    msg_.motor = std::move(arg);
    return Init_WheelTemperature_swivel(msg_);
  }

private:
  ::kalman_interfaces::msg::WheelTemperature msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::WheelTemperature>()
{
  return kalman_interfaces::msg::builder::Init_WheelTemperature_motor();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__BUILDER_HPP_

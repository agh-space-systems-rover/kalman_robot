// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/drill_telemetry__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_DrillTelemetry_autonomy_state
{
public:
  explicit Init_DrillTelemetry_autonomy_state(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::DrillTelemetry autonomy_state(::kalman_interfaces::msg::DrillTelemetry::_autonomy_state_type arg)
  {
    msg_.autonomy_state = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_based
{
public:
  explicit Init_DrillTelemetry_based(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_autonomy_state based(::kalman_interfaces::msg::DrillTelemetry::_based_type arg)
  {
    msg_.based = std::move(arg);
    return Init_DrillTelemetry_autonomy_state(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_autonomy_active
{
public:
  explicit Init_DrillTelemetry_autonomy_active(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_based autonomy_active(::kalman_interfaces::msg::DrillTelemetry::_autonomy_active_type arg)
  {
    msg_.autonomy_active = std::move(arg);
    return Init_DrillTelemetry_based(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_lower_limit_pressed
{
public:
  explicit Init_DrillTelemetry_lower_limit_pressed(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_autonomy_active lower_limit_pressed(::kalman_interfaces::msg::DrillTelemetry::_lower_limit_pressed_type arg)
  {
    msg_.lower_limit_pressed = std::move(arg);
    return Init_DrillTelemetry_autonomy_active(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_upper_limit_pressed
{
public:
  explicit Init_DrillTelemetry_upper_limit_pressed(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_lower_limit_pressed upper_limit_pressed(::kalman_interfaces::msg::DrillTelemetry::_upper_limit_pressed_type arg)
  {
    msg_.upper_limit_pressed = std::move(arg);
    return Init_DrillTelemetry_lower_limit_pressed(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_flags
{
public:
  explicit Init_DrillTelemetry_flags(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_upper_limit_pressed flags(::kalman_interfaces::msg::DrillTelemetry::_flags_type arg)
  {
    msg_.flags = std::move(arg);
    return Init_DrillTelemetry_upper_limit_pressed(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_drill_current
{
public:
  explicit Init_DrillTelemetry_drill_current(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_flags drill_current(::kalman_interfaces::msg::DrillTelemetry::_drill_current_type arg)
  {
    msg_.drill_current = std::move(arg);
    return Init_DrillTelemetry_flags(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_rack_current
{
public:
  explicit Init_DrillTelemetry_rack_current(::kalman_interfaces::msg::DrillTelemetry & msg)
  : msg_(msg)
  {}
  Init_DrillTelemetry_drill_current rack_current(::kalman_interfaces::msg::DrillTelemetry::_rack_current_type arg)
  {
    msg_.rack_current = std::move(arg);
    return Init_DrillTelemetry_drill_current(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

class Init_DrillTelemetry_depth_mm
{
public:
  Init_DrillTelemetry_depth_mm()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_DrillTelemetry_rack_current depth_mm(::kalman_interfaces::msg::DrillTelemetry::_depth_mm_type arg)
  {
    msg_.depth_mm = std::move(arg);
    return Init_DrillTelemetry_rack_current(msg_);
  }

private:
  ::kalman_interfaces::msg::DrillTelemetry msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::DrillTelemetry>()
{
  return kalman_interfaces::msg::builder::Init_DrillTelemetry_depth_mm();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__BUILDER_HPP_

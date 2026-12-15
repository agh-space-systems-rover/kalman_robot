// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/SupervisorMappingGoal.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/supervisor_mapping_goal__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_SupervisorMappingGoal_location
{
public:
  explicit Init_SupervisorMappingGoal_location(::kalman_interfaces::msg::SupervisorMappingGoal & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::SupervisorMappingGoal location(::kalman_interfaces::msg::SupervisorMappingGoal::_location_type arg)
  {
    msg_.location = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::SupervisorMappingGoal msg_;
};

class Init_SupervisorMappingGoal_type
{
public:
  Init_SupervisorMappingGoal_type()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SupervisorMappingGoal_location type(::kalman_interfaces::msg::SupervisorMappingGoal::_type_type arg)
  {
    msg_.type = std::move(arg);
    return Init_SupervisorMappingGoal_location(msg_);
  }

private:
  ::kalman_interfaces::msg::SupervisorMappingGoal msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::SupervisorMappingGoal>()
{
  return kalman_interfaces::msg::builder::Init_SupervisorMappingGoal_type();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__BUILDER_HPP_

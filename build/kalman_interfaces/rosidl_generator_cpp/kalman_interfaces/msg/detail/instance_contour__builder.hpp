// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/InstanceContour.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/instance_contour__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_InstanceContour_points
{
public:
  explicit Init_InstanceContour_points(::kalman_interfaces::msg::InstanceContour & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::InstanceContour points(::kalman_interfaces::msg::InstanceContour::_points_type arg)
  {
    msg_.points = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContour msg_;
};

class Init_InstanceContour_score
{
public:
  explicit Init_InstanceContour_score(::kalman_interfaces::msg::InstanceContour & msg)
  : msg_(msg)
  {}
  Init_InstanceContour_points score(::kalman_interfaces::msg::InstanceContour::_score_type arg)
  {
    msg_.score = std::move(arg);
    return Init_InstanceContour_points(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContour msg_;
};

class Init_InstanceContour_class_id
{
public:
  explicit Init_InstanceContour_class_id(::kalman_interfaces::msg::InstanceContour & msg)
  : msg_(msg)
  {}
  Init_InstanceContour_score class_id(::kalman_interfaces::msg::InstanceContour::_class_id_type arg)
  {
    msg_.class_id = std::move(arg);
    return Init_InstanceContour_score(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContour msg_;
};

class Init_InstanceContour_id
{
public:
  Init_InstanceContour_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_InstanceContour_class_id id(::kalman_interfaces::msg::InstanceContour::_id_type arg)
  {
    msg_.id = std::move(arg);
    return Init_InstanceContour_class_id(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContour msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::InstanceContour>()
{
  return kalman_interfaces::msg::builder::Init_InstanceContour_id();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR__BUILDER_HPP_

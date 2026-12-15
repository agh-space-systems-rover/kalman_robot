// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/InstanceContourArray.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/instance_contour_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_InstanceContourArray_instances
{
public:
  explicit Init_InstanceContourArray_instances(::kalman_interfaces::msg::InstanceContourArray & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::InstanceContourArray instances(::kalman_interfaces::msg::InstanceContourArray::_instances_type arg)
  {
    msg_.instances = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContourArray msg_;
};

class Init_InstanceContourArray_image_height
{
public:
  explicit Init_InstanceContourArray_image_height(::kalman_interfaces::msg::InstanceContourArray & msg)
  : msg_(msg)
  {}
  Init_InstanceContourArray_instances image_height(::kalman_interfaces::msg::InstanceContourArray::_image_height_type arg)
  {
    msg_.image_height = std::move(arg);
    return Init_InstanceContourArray_instances(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContourArray msg_;
};

class Init_InstanceContourArray_image_width
{
public:
  explicit Init_InstanceContourArray_image_width(::kalman_interfaces::msg::InstanceContourArray & msg)
  : msg_(msg)
  {}
  Init_InstanceContourArray_image_height image_width(::kalman_interfaces::msg::InstanceContourArray::_image_width_type arg)
  {
    msg_.image_width = std::move(arg);
    return Init_InstanceContourArray_image_height(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContourArray msg_;
};

class Init_InstanceContourArray_header
{
public:
  Init_InstanceContourArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_InstanceContourArray_image_width header(::kalman_interfaces::msg::InstanceContourArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_InstanceContourArray_image_width(msg_);
  }

private:
  ::kalman_interfaces::msg::InstanceContourArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::InstanceContourArray>()
{
  return kalman_interfaces::msg::builder::Init_InstanceContourArray_header();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__BUILDER_HPP_

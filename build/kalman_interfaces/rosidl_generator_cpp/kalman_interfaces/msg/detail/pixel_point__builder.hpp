// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/PixelPoint.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/pixel_point__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_PixelPoint_y
{
public:
  explicit Init_PixelPoint_y(::kalman_interfaces::msg::PixelPoint & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::PixelPoint y(::kalman_interfaces::msg::PixelPoint::_y_type arg)
  {
    msg_.y = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::PixelPoint msg_;
};

class Init_PixelPoint_x
{
public:
  Init_PixelPoint_x()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PixelPoint_y x(::kalman_interfaces::msg::PixelPoint::_x_type arg)
  {
    msg_.x = std::move(arg);
    return Init_PixelPoint_y(msg_);
  }

private:
  ::kalman_interfaces::msg::PixelPoint msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::PixelPoint>()
{
  return kalman_interfaces::msg::builder::Init_PixelPoint_x();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__PIXEL_POINT__BUILDER_HPP_

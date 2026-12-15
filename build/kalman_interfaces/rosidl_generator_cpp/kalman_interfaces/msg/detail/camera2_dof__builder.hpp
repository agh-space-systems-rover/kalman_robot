// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:msg/Camera2Dof.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__BUILDER_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/msg/detail/camera2_dof__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace msg
{

namespace builder
{

class Init_Camera2Dof_pitch
{
public:
  explicit Init_Camera2Dof_pitch(::kalman_interfaces::msg::Camera2Dof & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::msg::Camera2Dof pitch(::kalman_interfaces::msg::Camera2Dof::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::msg::Camera2Dof msg_;
};

class Init_Camera2Dof_yaw
{
public:
  explicit Init_Camera2Dof_yaw(::kalman_interfaces::msg::Camera2Dof & msg)
  : msg_(msg)
  {}
  Init_Camera2Dof_pitch yaw(::kalman_interfaces::msg::Camera2Dof::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_Camera2Dof_pitch(msg_);
  }

private:
  ::kalman_interfaces::msg::Camera2Dof msg_;
};

class Init_Camera2Dof_camera_id
{
public:
  Init_Camera2Dof_camera_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Camera2Dof_yaw camera_id(::kalman_interfaces::msg::Camera2Dof::_camera_id_type arg)
  {
    msg_.camera_id = std::move(arg);
    return Init_Camera2Dof_yaw(msg_);
  }

private:
  ::kalman_interfaces::msg::Camera2Dof msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::msg::Camera2Dof>()
{
  return kalman_interfaces::msg::builder::Init_Camera2Dof_camera_id();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__BUILDER_HPP_

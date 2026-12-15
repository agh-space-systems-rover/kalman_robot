// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/Drive.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__Drive __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__Drive __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Drive_
{
  using Type = Drive_<ContainerAllocator>;

  explicit Drive_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->speed = 0.0f;
      this->inv_radius = 0.0f;
      this->sin_angle = 0.0f;
      this->rotation = 0.0f;
    }
  }

  explicit Drive_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->speed = 0.0f;
      this->inv_radius = 0.0f;
      this->sin_angle = 0.0f;
      this->rotation = 0.0f;
    }
  }

  // field types and members
  using _speed_type =
    float;
  _speed_type speed;
  using _inv_radius_type =
    float;
  _inv_radius_type inv_radius;
  using _sin_angle_type =
    float;
  _sin_angle_type sin_angle;
  using _rotation_type =
    float;
  _rotation_type rotation;

  // setters for named parameter idiom
  Type & set__speed(
    const float & _arg)
  {
    this->speed = _arg;
    return *this;
  }
  Type & set__inv_radius(
    const float & _arg)
  {
    this->inv_radius = _arg;
    return *this;
  }
  Type & set__sin_angle(
    const float & _arg)
  {
    this->sin_angle = _arg;
    return *this;
  }
  Type & set__rotation(
    const float & _arg)
  {
    this->rotation = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::Drive_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::Drive_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Drive_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Drive_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__Drive
    std::shared_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__Drive
    std::shared_ptr<kalman_interfaces::msg::Drive_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Drive_ & other) const
  {
    if (this->speed != other.speed) {
      return false;
    }
    if (this->inv_radius != other.inv_radius) {
      return false;
    }
    if (this->sin_angle != other.sin_angle) {
      return false;
    }
    if (this->rotation != other.rotation) {
      return false;
    }
    return true;
  }
  bool operator!=(const Drive_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Drive_

// alias to use template instance with default allocator
using Drive =
  kalman_interfaces::msg::Drive_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRIVE__STRUCT_HPP_

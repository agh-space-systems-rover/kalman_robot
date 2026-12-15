// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/WheelTemperature.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__WheelTemperature __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__WheelTemperature __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct WheelTemperature_
{
  using Type = WheelTemperature_<ContainerAllocator>;

  explicit WheelTemperature_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->motor = 0.0f;
      this->swivel = 0.0f;
    }
  }

  explicit WheelTemperature_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->motor = 0.0f;
      this->swivel = 0.0f;
    }
  }

  // field types and members
  using _motor_type =
    float;
  _motor_type motor;
  using _swivel_type =
    float;
  _swivel_type swivel;

  // setters for named parameter idiom
  Type & set__motor(
    const float & _arg)
  {
    this->motor = _arg;
    return *this;
  }
  Type & set__swivel(
    const float & _arg)
  {
    this->swivel = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__WheelTemperature
    std::shared_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__WheelTemperature
    std::shared_ptr<kalman_interfaces::msg::WheelTemperature_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const WheelTemperature_ & other) const
  {
    if (this->motor != other.motor) {
      return false;
    }
    if (this->swivel != other.swivel) {
      return false;
    }
    return true;
  }
  bool operator!=(const WheelTemperature_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct WheelTemperature_

// alias to use template instance with default allocator
using WheelTemperature =
  kalman_interfaces::msg::WheelTemperature_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__WHEEL_TEMPERATURE__STRUCT_HPP_

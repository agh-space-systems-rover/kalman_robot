// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArmValues.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArmValues __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArmValues __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmValues_
{
  using Type = ArmValues_<ContainerAllocator>;

  explicit ArmValues_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<float, 6>::iterator, float>(this->joints.begin(), this->joints.end(), 0.0f);
      this->jaw = 0.0f;
    }
  }

  explicit ArmValues_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    joints(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<float, 6>::iterator, float>(this->joints.begin(), this->joints.end(), 0.0f);
      this->jaw = 0.0f;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _joints_type =
    std::array<float, 6>;
  _joints_type joints;
  using _jaw_type =
    float;
  _jaw_type jaw;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__joints(
    const std::array<float, 6> & _arg)
  {
    this->joints = _arg;
    return *this;
  }
  Type & set__jaw(
    const float & _arg)
  {
    this->jaw = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArmValues_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArmValues_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmValues_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmValues_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArmValues
    std::shared_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArmValues
    std::shared_ptr<kalman_interfaces::msg::ArmValues_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmValues_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->joints != other.joints) {
      return false;
    }
    if (this->jaw != other.jaw) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmValues_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmValues_

// alias to use template instance with default allocator
using ArmValues =
  kalman_interfaces::msg::ArmValues_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_VALUES__STRUCT_HPP_

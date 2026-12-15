// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArmCompressed.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArmCompressed __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArmCompressed __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmCompressed_
{
  using Type = ArmCompressed_<ContainerAllocator>;

  explicit ArmCompressed_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->joints_mask = 0;
    }
  }

  explicit ArmCompressed_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->joints_mask = 0;
    }
  }

  // field types and members
  using _joints_mask_type =
    uint8_t;
  _joints_mask_type joints_mask;
  using _joints_data_type =
    std::vector<uint8_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<uint8_t>>;
  _joints_data_type joints_data;

  // setters for named parameter idiom
  Type & set__joints_mask(
    const uint8_t & _arg)
  {
    this->joints_mask = _arg;
    return *this;
  }
  Type & set__joints_data(
    const std::vector<uint8_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<uint8_t>> & _arg)
  {
    this->joints_data = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArmCompressed
    std::shared_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArmCompressed
    std::shared_ptr<kalman_interfaces::msg::ArmCompressed_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmCompressed_ & other) const
  {
    if (this->joints_mask != other.joints_mask) {
      return false;
    }
    if (this->joints_data != other.joints_data) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmCompressed_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmCompressed_

// alias to use template instance with default allocator
using ArmCompressed =
  kalman_interfaces::msg::ArmCompressed_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_COMPRESSED__STRUCT_HPP_

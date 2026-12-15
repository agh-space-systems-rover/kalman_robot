// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArmPoseSelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArmPoseSelect __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArmPoseSelect __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmPoseSelect_
{
  using Type = ArmPoseSelect_<ContainerAllocator>;

  explicit ArmPoseSelect_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->pose_id = 0;
    }
  }

  explicit ArmPoseSelect_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->pose_id = 0;
    }
  }

  // field types and members
  using _pose_id_type =
    uint8_t;
  _pose_id_type pose_id;

  // setters for named parameter idiom
  Type & set__pose_id(
    const uint8_t & _arg)
  {
    this->pose_id = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t RESET_4_AND_6 =
    0u;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArmPoseSelect
    std::shared_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArmPoseSelect
    std::shared_ptr<kalman_interfaces::msg::ArmPoseSelect_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmPoseSelect_ & other) const
  {
    if (this->pose_id != other.pose_id) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmPoseSelect_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmPoseSelect_

// alias to use template instance with default allocator
using ArmPoseSelect =
  kalman_interfaces::msg::ArmPoseSelect_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ArmPoseSelect_<ContainerAllocator>::RESET_4_AND_6;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_POSE_SELECT__STRUCT_HPP_

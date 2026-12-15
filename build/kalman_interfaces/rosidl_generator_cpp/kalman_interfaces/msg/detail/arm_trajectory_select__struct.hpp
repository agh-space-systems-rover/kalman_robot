// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArmTrajectorySelect.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArmTrajectorySelect __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArmTrajectorySelect __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmTrajectorySelect_
{
  using Type = ArmTrajectorySelect_<ContainerAllocator>;

  explicit ArmTrajectorySelect_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->trajectory_id = 0;
    }
  }

  explicit ArmTrajectorySelect_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->trajectory_id = 0;
    }
  }

  // field types and members
  using _trajectory_id_type =
    uint8_t;
  _trajectory_id_type trajectory_id;

  // setters for named parameter idiom
  Type & set__trajectory_id(
    const uint8_t & _arg)
  {
    this->trajectory_id = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t GOAL =
    0u;
  static constexpr uint8_t SCIENCE_GOAL =
    1u;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArmTrajectorySelect
    std::shared_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArmTrajectorySelect
    std::shared_ptr<kalman_interfaces::msg::ArmTrajectorySelect_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmTrajectorySelect_ & other) const
  {
    if (this->trajectory_id != other.trajectory_id) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmTrajectorySelect_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmTrajectorySelect_

// alias to use template instance with default allocator
using ArmTrajectorySelect =
  kalman_interfaces::msg::ArmTrajectorySelect_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ArmTrajectorySelect_<ContainerAllocator>::GOAL;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ArmTrajectorySelect_<ContainerAllocator>::SCIENCE_GOAL;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_TRAJECTORY_SELECT__STRUCT_HPP_

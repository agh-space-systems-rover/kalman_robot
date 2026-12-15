// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/SupervisorMappingGoal.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'location'
#include "geometry_msgs/msg/detail/point__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__SupervisorMappingGoal __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__SupervisorMappingGoal __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct SupervisorMappingGoal_
{
  using Type = SupervisorMappingGoal_<ContainerAllocator>;

  explicit SupervisorMappingGoal_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : location(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0;
    }
  }

  explicit SupervisorMappingGoal_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : location(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0;
    }
  }

  // field types and members
  using _type_type =
    uint8_t;
  _type_type type;
  using _location_type =
    geometry_msgs::msg::Point_<ContainerAllocator>;
  _location_type location;

  // setters for named parameter idiom
  Type & set__type(
    const uint8_t & _arg)
  {
    this->type = _arg;
    return *this;
  }
  Type & set__location(
    const geometry_msgs::msg::Point_<ContainerAllocator> & _arg)
  {
    this->location = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t NAVIGATE_TO_PRECISE_LOCATION =
    0u;
  static constexpr uint8_t NAVIGATE_TO_ROUGH_LOCATION =
    1u;
  static constexpr uint8_t ATTEMPT_LOOP_CLOSURE =
    2u;
  static constexpr uint8_t TAKE_PHOTOS =
    3u;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__SupervisorMappingGoal
    std::shared_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__SupervisorMappingGoal
    std::shared_ptr<kalman_interfaces::msg::SupervisorMappingGoal_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const SupervisorMappingGoal_ & other) const
  {
    if (this->type != other.type) {
      return false;
    }
    if (this->location != other.location) {
      return false;
    }
    return true;
  }
  bool operator!=(const SupervisorMappingGoal_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct SupervisorMappingGoal_

// alias to use template instance with default allocator
using SupervisorMappingGoal =
  kalman_interfaces::msg::SupervisorMappingGoal_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t SupervisorMappingGoal_<ContainerAllocator>::NAVIGATE_TO_PRECISE_LOCATION;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t SupervisorMappingGoal_<ContainerAllocator>::NAVIGATE_TO_ROUGH_LOCATION;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t SupervisorMappingGoal_<ContainerAllocator>::ATTEMPT_LOOP_CLOSURE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t SupervisorMappingGoal_<ContainerAllocator>::TAKE_PHOTOS;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__STRUCT_HPP_

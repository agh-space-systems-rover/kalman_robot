// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/Drill.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__Drill __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__Drill __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Drill_
{
  using Type = Drill_<ContainerAllocator>;

  explicit Drill_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->rack = 0.0f;
      this->drill = 0.0f;
    }
  }

  explicit Drill_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->rack = 0.0f;
      this->drill = 0.0f;
    }
  }

  // field types and members
  using _rack_type =
    float;
  _rack_type rack;
  using _drill_type =
    float;
  _drill_type drill;

  // setters for named parameter idiom
  Type & set__rack(
    const float & _arg)
  {
    this->rack = _arg;
    return *this;
  }
  Type & set__drill(
    const float & _arg)
  {
    this->drill = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::Drill_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::Drill_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Drill_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Drill_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__Drill
    std::shared_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__Drill
    std::shared_ptr<kalman_interfaces::msg::Drill_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Drill_ & other) const
  {
    if (this->rack != other.rack) {
      return false;
    }
    if (this->drill != other.drill) {
      return false;
    }
    return true;
  }
  bool operator!=(const Drill_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Drill_

// alias to use template instance with default allocator
using Drill =
  kalman_interfaces::msg::Drill_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL__STRUCT_HPP_

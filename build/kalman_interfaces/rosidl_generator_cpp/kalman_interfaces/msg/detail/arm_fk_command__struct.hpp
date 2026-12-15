// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArmFkCommand.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArmFkCommand __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArmFkCommand __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmFkCommand_
{
  using Type = ArmFkCommand_<ContainerAllocator>;

  explicit ArmFkCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->gripper = 0.0;
      this->joint_1 = 0.0;
      this->joint_2 = 0.0;
      this->joint_3 = 0.0;
      this->joint_4 = 0.0;
      this->joint_5 = 0.0;
      this->joint_6 = 0.0;
    }
  }

  explicit ArmFkCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->gripper = 0.0;
      this->joint_1 = 0.0;
      this->joint_2 = 0.0;
      this->joint_3 = 0.0;
      this->joint_4 = 0.0;
      this->joint_5 = 0.0;
      this->joint_6 = 0.0;
    }
  }

  // field types and members
  using _gripper_type =
    double;
  _gripper_type gripper;
  using _joint_1_type =
    double;
  _joint_1_type joint_1;
  using _joint_2_type =
    double;
  _joint_2_type joint_2;
  using _joint_3_type =
    double;
  _joint_3_type joint_3;
  using _joint_4_type =
    double;
  _joint_4_type joint_4;
  using _joint_5_type =
    double;
  _joint_5_type joint_5;
  using _joint_6_type =
    double;
  _joint_6_type joint_6;

  // setters for named parameter idiom
  Type & set__gripper(
    const double & _arg)
  {
    this->gripper = _arg;
    return *this;
  }
  Type & set__joint_1(
    const double & _arg)
  {
    this->joint_1 = _arg;
    return *this;
  }
  Type & set__joint_2(
    const double & _arg)
  {
    this->joint_2 = _arg;
    return *this;
  }
  Type & set__joint_3(
    const double & _arg)
  {
    this->joint_3 = _arg;
    return *this;
  }
  Type & set__joint_4(
    const double & _arg)
  {
    this->joint_4 = _arg;
    return *this;
  }
  Type & set__joint_5(
    const double & _arg)
  {
    this->joint_5 = _arg;
    return *this;
  }
  Type & set__joint_6(
    const double & _arg)
  {
    this->joint_6 = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArmFkCommand
    std::shared_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArmFkCommand
    std::shared_ptr<kalman_interfaces::msg::ArmFkCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmFkCommand_ & other) const
  {
    if (this->gripper != other.gripper) {
      return false;
    }
    if (this->joint_1 != other.joint_1) {
      return false;
    }
    if (this->joint_2 != other.joint_2) {
      return false;
    }
    if (this->joint_3 != other.joint_3) {
      return false;
    }
    if (this->joint_4 != other.joint_4) {
      return false;
    }
    if (this->joint_5 != other.joint_5) {
      return false;
    }
    if (this->joint_6 != other.joint_6) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmFkCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmFkCommand_

// alias to use template instance with default allocator
using ArmFkCommand =
  kalman_interfaces::msg::ArmFkCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARM_FK_COMMAND__STRUCT_HPP_

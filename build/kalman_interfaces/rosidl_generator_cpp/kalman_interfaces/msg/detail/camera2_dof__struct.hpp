// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/Camera2Dof.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__Camera2Dof __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__Camera2Dof __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Camera2Dof_
{
  using Type = Camera2Dof_<ContainerAllocator>;

  explicit Camera2Dof_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->camera_id = 0;
      this->yaw = 0.0f;
      this->pitch = 0.0f;
    }
  }

  explicit Camera2Dof_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->camera_id = 0;
      this->yaw = 0.0f;
      this->pitch = 0.0f;
    }
  }

  // field types and members
  using _camera_id_type =
    uint8_t;
  _camera_id_type camera_id;
  using _yaw_type =
    float;
  _yaw_type yaw;
  using _pitch_type =
    float;
  _pitch_type pitch;

  // setters for named parameter idiom
  Type & set__camera_id(
    const uint8_t & _arg)
  {
    this->camera_id = _arg;
    return *this;
  }
  Type & set__yaw(
    const float & _arg)
  {
    this->yaw = _arg;
    return *this;
  }
  Type & set__pitch(
    const float & _arg)
  {
    this->pitch = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__Camera2Dof
    std::shared_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__Camera2Dof
    std::shared_ptr<kalman_interfaces::msg::Camera2Dof_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Camera2Dof_ & other) const
  {
    if (this->camera_id != other.camera_id) {
      return false;
    }
    if (this->yaw != other.yaw) {
      return false;
    }
    if (this->pitch != other.pitch) {
      return false;
    }
    return true;
  }
  bool operator!=(const Camera2Dof_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Camera2Dof_

// alias to use template instance with default allocator
using Camera2Dof =
  kalman_interfaces::msg::Camera2Dof_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__CAMERA2_DOF__STRUCT_HPP_

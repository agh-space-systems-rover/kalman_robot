// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__DrillTelemetry __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__DrillTelemetry __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct DrillTelemetry_
{
  using Type = DrillTelemetry_<ContainerAllocator>;

  explicit DrillTelemetry_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->depth_mm = 0.0f;
      this->rack_current = 0.0f;
      this->drill_current = 0.0f;
      this->flags = 0;
      this->upper_limit_pressed = false;
      this->lower_limit_pressed = false;
      this->autonomy_active = false;
      this->based = false;
      this->autonomy_state = 0;
    }
  }

  explicit DrillTelemetry_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->depth_mm = 0.0f;
      this->rack_current = 0.0f;
      this->drill_current = 0.0f;
      this->flags = 0;
      this->upper_limit_pressed = false;
      this->lower_limit_pressed = false;
      this->autonomy_active = false;
      this->based = false;
      this->autonomy_state = 0;
    }
  }

  // field types and members
  using _depth_mm_type =
    float;
  _depth_mm_type depth_mm;
  using _rack_current_type =
    float;
  _rack_current_type rack_current;
  using _drill_current_type =
    float;
  _drill_current_type drill_current;
  using _flags_type =
    uint8_t;
  _flags_type flags;
  using _upper_limit_pressed_type =
    bool;
  _upper_limit_pressed_type upper_limit_pressed;
  using _lower_limit_pressed_type =
    bool;
  _lower_limit_pressed_type lower_limit_pressed;
  using _autonomy_active_type =
    bool;
  _autonomy_active_type autonomy_active;
  using _based_type =
    bool;
  _based_type based;
  using _autonomy_state_type =
    uint8_t;
  _autonomy_state_type autonomy_state;

  // setters for named parameter idiom
  Type & set__depth_mm(
    const float & _arg)
  {
    this->depth_mm = _arg;
    return *this;
  }
  Type & set__rack_current(
    const float & _arg)
  {
    this->rack_current = _arg;
    return *this;
  }
  Type & set__drill_current(
    const float & _arg)
  {
    this->drill_current = _arg;
    return *this;
  }
  Type & set__flags(
    const uint8_t & _arg)
  {
    this->flags = _arg;
    return *this;
  }
  Type & set__upper_limit_pressed(
    const bool & _arg)
  {
    this->upper_limit_pressed = _arg;
    return *this;
  }
  Type & set__lower_limit_pressed(
    const bool & _arg)
  {
    this->lower_limit_pressed = _arg;
    return *this;
  }
  Type & set__autonomy_active(
    const bool & _arg)
  {
    this->autonomy_active = _arg;
    return *this;
  }
  Type & set__based(
    const bool & _arg)
  {
    this->based = _arg;
    return *this;
  }
  Type & set__autonomy_state(
    const uint8_t & _arg)
  {
    this->autonomy_state = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__DrillTelemetry
    std::shared_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__DrillTelemetry
    std::shared_ptr<kalman_interfaces::msg::DrillTelemetry_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const DrillTelemetry_ & other) const
  {
    if (this->depth_mm != other.depth_mm) {
      return false;
    }
    if (this->rack_current != other.rack_current) {
      return false;
    }
    if (this->drill_current != other.drill_current) {
      return false;
    }
    if (this->flags != other.flags) {
      return false;
    }
    if (this->upper_limit_pressed != other.upper_limit_pressed) {
      return false;
    }
    if (this->lower_limit_pressed != other.lower_limit_pressed) {
      return false;
    }
    if (this->autonomy_active != other.autonomy_active) {
      return false;
    }
    if (this->based != other.based) {
      return false;
    }
    if (this->autonomy_state != other.autonomy_state) {
      return false;
    }
    return true;
  }
  bool operator!=(const DrillTelemetry_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct DrillTelemetry_

// alias to use template instance with default allocator
using DrillTelemetry =
  kalman_interfaces::msg::DrillTelemetry_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__DRILL_TELEMETRY__STRUCT_HPP_

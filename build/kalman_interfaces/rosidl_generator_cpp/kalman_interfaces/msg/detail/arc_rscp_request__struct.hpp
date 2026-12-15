// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArcRscpRequest.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArcRscpRequest __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArcRscpRequest __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArcRscpRequest_
{
  using Type = ArcRscpRequest_<ContainerAllocator>;

  explicit ArcRscpRequest_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0l;
      this->arm = false;
      this->stage = 0ul;
      this->latitude = 0.0;
      this->longitude = 0.0;
      this->radius = 0.0f;
    }
  }

  explicit ArcRscpRequest_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0l;
      this->arm = false;
      this->stage = 0ul;
      this->latitude = 0.0;
      this->longitude = 0.0;
      this->radius = 0.0f;
    }
  }

  // field types and members
  using _type_type =
    int32_t;
  _type_type type;
  using _arm_type =
    bool;
  _arm_type arm;
  using _stage_type =
    uint32_t;
  _stage_type stage;
  using _latitude_type =
    double;
  _latitude_type latitude;
  using _longitude_type =
    double;
  _longitude_type longitude;
  using _radius_type =
    float;
  _radius_type radius;

  // setters for named parameter idiom
  Type & set__type(
    const int32_t & _arg)
  {
    this->type = _arg;
    return *this;
  }
  Type & set__arm(
    const bool & _arg)
  {
    this->arm = _arg;
    return *this;
  }
  Type & set__stage(
    const uint32_t & _arg)
  {
    this->stage = _arg;
    return *this;
  }
  Type & set__latitude(
    const double & _arg)
  {
    this->latitude = _arg;
    return *this;
  }
  Type & set__longitude(
    const double & _arg)
  {
    this->longitude = _arg;
    return *this;
  }
  Type & set__radius(
    const float & _arg)
  {
    this->radius = _arg;
    return *this;
  }

  // constant declarations
  static constexpr int32_t ARM_DISARM =
    0;
  static constexpr int32_t SET_STAGE =
    1;
  static constexpr int32_t NAV_TO_GPS =
    2;
  static constexpr int32_t SEARCH_AREA =
    3;
  static constexpr int32_t START_EXPLORATION =
    4;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArcRscpRequest
    std::shared_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArcRscpRequest
    std::shared_ptr<kalman_interfaces::msg::ArcRscpRequest_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArcRscpRequest_ & other) const
  {
    if (this->type != other.type) {
      return false;
    }
    if (this->arm != other.arm) {
      return false;
    }
    if (this->stage != other.stage) {
      return false;
    }
    if (this->latitude != other.latitude) {
      return false;
    }
    if (this->longitude != other.longitude) {
      return false;
    }
    if (this->radius != other.radius) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArcRscpRequest_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArcRscpRequest_

// alias to use template instance with default allocator
using ArcRscpRequest =
  kalman_interfaces::msg::ArcRscpRequest_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpRequest_<ContainerAllocator>::ARM_DISARM;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpRequest_<ContainerAllocator>::SET_STAGE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpRequest_<ContainerAllocator>::NAV_TO_GPS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpRequest_<ContainerAllocator>::SEARCH_AREA;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpRequest_<ContainerAllocator>::START_EXPLORATION;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_REQUEST__STRUCT_HPP_

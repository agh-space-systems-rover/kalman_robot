// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/ArcRscpResponse.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__ArcRscpResponse __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__ArcRscpResponse __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArcRscpResponse_
{
  using Type = ArcRscpResponse_<ContainerAllocator>;

  explicit ArcRscpResponse_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0l;
      this->latitude = 0.0;
      this->longitude = 0.0;
      this->altitude = 0.0f;
      this->distance = 0.0;
      this->message = "";
      this->rover_state = 0l;
      this->heading = 0.0;
      this->voltage = 0.0f;
      this->current = 0.0f;
      this->state_of_charge = 0.0f;
    }
  }

  explicit ArcRscpResponse_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->type = 0l;
      this->latitude = 0.0;
      this->longitude = 0.0;
      this->altitude = 0.0f;
      this->distance = 0.0;
      this->message = "";
      this->rover_state = 0l;
      this->heading = 0.0;
      this->voltage = 0.0f;
      this->current = 0.0f;
      this->state_of_charge = 0.0f;
    }
  }

  // field types and members
  using _type_type =
    int32_t;
  _type_type type;
  using _latitude_type =
    double;
  _latitude_type latitude;
  using _longitude_type =
    double;
  _longitude_type longitude;
  using _altitude_type =
    float;
  _altitude_type altitude;
  using _distance_type =
    double;
  _distance_type distance;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;
  using _rover_state_type =
    int32_t;
  _rover_state_type rover_state;
  using _heading_type =
    double;
  _heading_type heading;
  using _voltage_type =
    float;
  _voltage_type voltage;
  using _current_type =
    float;
  _current_type current;
  using _state_of_charge_type =
    float;
  _state_of_charge_type state_of_charge;

  // setters for named parameter idiom
  Type & set__type(
    const int32_t & _arg)
  {
    this->type = _arg;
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
  Type & set__altitude(
    const float & _arg)
  {
    this->altitude = _arg;
    return *this;
  }
  Type & set__distance(
    const double & _arg)
  {
    this->distance = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }
  Type & set__rover_state(
    const int32_t & _arg)
  {
    this->rover_state = _arg;
    return *this;
  }
  Type & set__heading(
    const double & _arg)
  {
    this->heading = _arg;
    return *this;
  }
  Type & set__voltage(
    const float & _arg)
  {
    this->voltage = _arg;
    return *this;
  }
  Type & set__current(
    const float & _arg)
  {
    this->current = _arg;
    return *this;
  }
  Type & set__state_of_charge(
    const float & _arg)
  {
    this->state_of_charge = _arg;
    return *this;
  }

  // constant declarations
  static constexpr int32_t ACK =
    0;
  static constexpr int32_t TASK_FINISHED =
    1;
  static constexpr int32_t GPS_COORDINATE =
    2;
  static constexpr int32_t DISTANCE =
    3;
  static constexpr int32_t MESSAGE =
    4;
  static constexpr int32_t ROVER_STATUS =
    5;
  static constexpr int32_t ROVER_STATE_DISARMED =
    0;
  static constexpr int32_t ROVER_STATE_AUTONOMOUS =
    1;
  static constexpr int32_t ROVER_STATE_MANUAL =
    2;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__ArcRscpResponse
    std::shared_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__ArcRscpResponse
    std::shared_ptr<kalman_interfaces::msg::ArcRscpResponse_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArcRscpResponse_ & other) const
  {
    if (this->type != other.type) {
      return false;
    }
    if (this->latitude != other.latitude) {
      return false;
    }
    if (this->longitude != other.longitude) {
      return false;
    }
    if (this->altitude != other.altitude) {
      return false;
    }
    if (this->distance != other.distance) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    if (this->rover_state != other.rover_state) {
      return false;
    }
    if (this->heading != other.heading) {
      return false;
    }
    if (this->voltage != other.voltage) {
      return false;
    }
    if (this->current != other.current) {
      return false;
    }
    if (this->state_of_charge != other.state_of_charge) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArcRscpResponse_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArcRscpResponse_

// alias to use template instance with default allocator
using ArcRscpResponse =
  kalman_interfaces::msg::ArcRscpResponse_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::ACK;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::TASK_FINISHED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::GPS_COORDINATE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::DISTANCE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::MESSAGE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::ROVER_STATUS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::ROVER_STATE_DISARMED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::ROVER_STATE_AUTONOMOUS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr int32_t ArcRscpResponse_<ContainerAllocator>::ROVER_STATE_MANUAL;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__ARC_RSCP_RESPONSE__STRUCT_HPP_

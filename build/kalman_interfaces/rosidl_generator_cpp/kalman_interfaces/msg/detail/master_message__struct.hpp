// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/MasterMessage.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__MasterMessage __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__MasterMessage __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct MasterMessage_
{
  using Type = MasterMessage_<ContainerAllocator>;

  explicit MasterMessage_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->cmd = 0;
    }
  }

  explicit MasterMessage_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->cmd = 0;
    }
  }

  // field types and members
  using _cmd_type =
    uint8_t;
  _cmd_type cmd;
  using _data_type =
    std::vector<uint8_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<uint8_t>>;
  _data_type data;

  // setters for named parameter idiom
  Type & set__cmd(
    const uint8_t & _arg)
  {
    this->cmd = _arg;
    return *this;
  }
  Type & set__data(
    const std::vector<uint8_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<uint8_t>> & _arg)
  {
    this->data = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t AUTONOMY_SWITCH =
    32u;
  static constexpr uint8_t MOTOR_SET_WHEELS =
    64u;
  static constexpr uint8_t MOTOR_GET_TEMPERATURE =
    66u;
  static constexpr uint8_t MOTOR_SET_ESTOP =
    67u;
  static constexpr uint8_t MOTOR_GET_ESTOP =
    69u;
  static constexpr uint8_t MOTOR_GET_WHEELS =
    79u;
  static constexpr uint8_t SERVO_SET =
    80u;
  static constexpr uint8_t SAND_STORAGE_CMD =
    83u;
  static constexpr uint8_t PH_RAIL =
    83u;
  static constexpr uint8_t SCALE_REQ =
    87u;
  static constexpr uint8_t PH_RES =
    92u;
  static constexpr uint8_t SCALE_RES =
    91u;
  static constexpr uint8_t PH_REQ =
    89u;
  static constexpr uint8_t LASER_DIST =
    90u;
  static constexpr uint8_t TO_UNIVERSAL =
    94u;
  static constexpr uint8_t UEUOS_SET_STATE =
    112u;
  static constexpr uint8_t UEUOS_SET_COLOR =
    113u;
  static constexpr uint8_t UEUOS_SET_EFFECT =
    114u;
  static constexpr uint8_t GS_TO_PC =
    128u;
  static constexpr uint8_t PC_TO_GS =
    129u;
  static constexpr uint8_t GS_TO_ESP =
    132u;
  static constexpr uint8_t ESP_TO_GS =
    133u;
  static constexpr uint8_t GS_TO_ARM =
    134u;
  static constexpr uint8_t ARM_TO_GS =
    135u;
  static constexpr uint8_t FEED_SET_CAMERA =
    177u;
  static constexpr uint8_t FEED_SET_CHANNEL =
    178u;
  static constexpr uint8_t FEED_SET_POWER =
    179u;
  static constexpr uint8_t ARM_SEND_SPACEMOUSE =
    180u;
  static constexpr uint8_t CAM_2DOF_SET =
    191u;
  static constexpr uint8_t DRILL_ARM =
    208u;
  static constexpr uint8_t DRILL_B_BRIDGE_SET =
    209u;
  static constexpr uint8_t DRILL_C_BRIDGE_SET =
    210u;
  static constexpr uint8_t DRILL_SET_DRILL_GEAR =
    211u;
  static constexpr uint8_t DRILL_AUTONOMY =
    213u;
  static constexpr uint8_t DRILL_TELEMETRY =
    214u;

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::MasterMessage_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::MasterMessage_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::MasterMessage_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::MasterMessage_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__MasterMessage
    std::shared_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__MasterMessage
    std::shared_ptr<kalman_interfaces::msg::MasterMessage_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const MasterMessage_ & other) const
  {
    if (this->cmd != other.cmd) {
      return false;
    }
    if (this->data != other.data) {
      return false;
    }
    return true;
  }
  bool operator!=(const MasterMessage_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct MasterMessage_

// alias to use template instance with default allocator
using MasterMessage =
  kalman_interfaces::msg::MasterMessage_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::AUTONOMY_SWITCH;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::MOTOR_SET_WHEELS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::MOTOR_GET_TEMPERATURE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::MOTOR_SET_ESTOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::MOTOR_GET_ESTOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::MOTOR_GET_WHEELS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::SERVO_SET;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::SAND_STORAGE_CMD;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::PH_RAIL;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::SCALE_REQ;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::PH_RES;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::SCALE_RES;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::PH_REQ;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::LASER_DIST;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::TO_UNIVERSAL;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::UEUOS_SET_STATE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::UEUOS_SET_COLOR;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::UEUOS_SET_EFFECT;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::GS_TO_PC;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::PC_TO_GS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::GS_TO_ESP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::ESP_TO_GS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::GS_TO_ARM;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::ARM_TO_GS;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::FEED_SET_CAMERA;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::FEED_SET_CHANNEL;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::FEED_SET_POWER;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::ARM_SEND_SPACEMOUSE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::CAM_2DOF_SET;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_ARM;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_B_BRIDGE_SET;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_C_BRIDGE_SET;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_SET_DRILL_GEAR;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_AUTONOMY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t MasterMessage_<ContainerAllocator>::DRILL_TELEMETRY;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__MASTER_MESSAGE__STRUCT_HPP_

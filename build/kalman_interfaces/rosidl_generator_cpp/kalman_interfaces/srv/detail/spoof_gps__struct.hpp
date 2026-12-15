// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:srv/SpoofGps.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_HPP_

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
#include "geographic_msgs/msg/detail/geo_point__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__srv__SpoofGps_Request __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__srv__SpoofGps_Request __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct SpoofGps_Request_
{
  using Type = SpoofGps_Request_<ContainerAllocator>;

  explicit SpoofGps_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : location(_init)
  {
    (void)_init;
  }

  explicit SpoofGps_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : location(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _location_type =
    geographic_msgs::msg::GeoPoint_<ContainerAllocator>;
  _location_type location;

  // setters for named parameter idiom
  Type & set__location(
    const geographic_msgs::msg::GeoPoint_<ContainerAllocator> & _arg)
  {
    this->location = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__srv__SpoofGps_Request
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__srv__SpoofGps_Request
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const SpoofGps_Request_ & other) const
  {
    if (this->location != other.location) {
      return false;
    }
    return true;
  }
  bool operator!=(const SpoofGps_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct SpoofGps_Request_

// alias to use template instance with default allocator
using SpoofGps_Request =
  kalman_interfaces::srv::SpoofGps_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace kalman_interfaces


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__srv__SpoofGps_Response __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__srv__SpoofGps_Response __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct SpoofGps_Response_
{
  using Type = SpoofGps_Response_<ContainerAllocator>;

  explicit SpoofGps_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->structure_needs_at_least_one_member = 0;
    }
  }

  explicit SpoofGps_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->structure_needs_at_least_one_member = 0;
    }
  }

  // field types and members
  using _structure_needs_at_least_one_member_type =
    uint8_t;
  _structure_needs_at_least_one_member_type structure_needs_at_least_one_member;


  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__srv__SpoofGps_Response
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__srv__SpoofGps_Response
    std::shared_ptr<kalman_interfaces::srv::SpoofGps_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const SpoofGps_Response_ & other) const
  {
    if (this->structure_needs_at_least_one_member != other.structure_needs_at_least_one_member) {
      return false;
    }
    return true;
  }
  bool operator!=(const SpoofGps_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct SpoofGps_Response_

// alias to use template instance with default allocator
using SpoofGps_Response =
  kalman_interfaces::srv::SpoofGps_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace kalman_interfaces

namespace kalman_interfaces
{

namespace srv
{

struct SpoofGps
{
  using Request = kalman_interfaces::srv::SpoofGps_Request;
  using Response = kalman_interfaces::srv::SpoofGps_Response;
};

}  // namespace srv

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__SRV__DETAIL__SPOOF_GPS__STRUCT_HPP_

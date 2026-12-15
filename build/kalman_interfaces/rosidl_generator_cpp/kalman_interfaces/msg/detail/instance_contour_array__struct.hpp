// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:msg/InstanceContourArray.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_HPP_
#define KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"
// Member 'instances'
#include "kalman_interfaces/msg/detail/instance_contour__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__msg__InstanceContourArray __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__msg__InstanceContourArray __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct InstanceContourArray_
{
  using Type = InstanceContourArray_<ContainerAllocator>;

  explicit InstanceContourArray_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->image_width = 0ul;
      this->image_height = 0ul;
    }
  }

  explicit InstanceContourArray_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->image_width = 0ul;
      this->image_height = 0ul;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _image_width_type =
    uint32_t;
  _image_width_type image_width;
  using _image_height_type =
    uint32_t;
  _image_height_type image_height;
  using _instances_type =
    std::vector<kalman_interfaces::msg::InstanceContour_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<kalman_interfaces::msg::InstanceContour_<ContainerAllocator>>>;
  _instances_type instances;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__image_width(
    const uint32_t & _arg)
  {
    this->image_width = _arg;
    return *this;
  }
  Type & set__image_height(
    const uint32_t & _arg)
  {
    this->image_height = _arg;
    return *this;
  }
  Type & set__instances(
    const std::vector<kalman_interfaces::msg::InstanceContour_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<kalman_interfaces::msg::InstanceContour_<ContainerAllocator>>> & _arg)
  {
    this->instances = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__msg__InstanceContourArray
    std::shared_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__msg__InstanceContourArray
    std::shared_ptr<kalman_interfaces::msg::InstanceContourArray_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const InstanceContourArray_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->image_width != other.image_width) {
      return false;
    }
    if (this->image_height != other.image_height) {
      return false;
    }
    if (this->instances != other.instances) {
      return false;
    }
    return true;
  }
  bool operator!=(const InstanceContourArray_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct InstanceContourArray_

// alias to use template instance with default allocator
using InstanceContourArray =
  kalman_interfaces::msg::InstanceContourArray_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__MSG__DETAIL__INSTANCE_CONTOUR_ARRAY__STRUCT_HPP_

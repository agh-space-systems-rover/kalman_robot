// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Request __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Request __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct ReadPkgConfigFile_Request_
{
  using Type = ReadPkgConfigFile_Request_<ContainerAllocator>;

  explicit ReadPkgConfigFile_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->pkg = "";
      this->path = "";
    }
  }

  explicit ReadPkgConfigFile_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : pkg(_alloc),
    path(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->pkg = "";
      this->path = "";
    }
  }

  // field types and members
  using _pkg_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _pkg_type pkg;
  using _path_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _path_type path;

  // setters for named parameter idiom
  Type & set__pkg(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->pkg = _arg;
    return *this;
  }
  Type & set__path(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->path = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Request
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Request
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ReadPkgConfigFile_Request_ & other) const
  {
    if (this->pkg != other.pkg) {
      return false;
    }
    if (this->path != other.path) {
      return false;
    }
    return true;
  }
  bool operator!=(const ReadPkgConfigFile_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ReadPkgConfigFile_Request_

// alias to use template instance with default allocator
using ReadPkgConfigFile_Request =
  kalman_interfaces::srv::ReadPkgConfigFile_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace kalman_interfaces


#ifndef _WIN32
# define DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Response __attribute__((deprecated))
#else
# define DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Response __declspec(deprecated)
#endif

namespace kalman_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct ReadPkgConfigFile_Response_
{
  using Type = ReadPkgConfigFile_Response_<ContainerAllocator>;

  explicit ReadPkgConfigFile_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->content = "";
      this->success = false;
    }
  }

  explicit ReadPkgConfigFile_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : content(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->content = "";
      this->success = false;
    }
  }

  // field types and members
  using _content_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _content_type content;
  using _success_type =
    bool;
  _success_type success;

  // setters for named parameter idiom
  Type & set__content(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->content = _arg;
    return *this;
  }
  Type & set__success(
    const bool & _arg)
  {
    this->success = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Response
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__kalman_interfaces__srv__ReadPkgConfigFile_Response
    std::shared_ptr<kalman_interfaces::srv::ReadPkgConfigFile_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ReadPkgConfigFile_Response_ & other) const
  {
    if (this->content != other.content) {
      return false;
    }
    if (this->success != other.success) {
      return false;
    }
    return true;
  }
  bool operator!=(const ReadPkgConfigFile_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ReadPkgConfigFile_Response_

// alias to use template instance with default allocator
using ReadPkgConfigFile_Response =
  kalman_interfaces::srv::ReadPkgConfigFile_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace kalman_interfaces

namespace kalman_interfaces
{

namespace srv
{

struct ReadPkgConfigFile
{
  using Request = kalman_interfaces::srv::ReadPkgConfigFile_Request;
  using Response = kalman_interfaces::srv::ReadPkgConfigFile_Response;
};

}  // namespace srv

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_HPP_

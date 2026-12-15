// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__BUILDER_HPP_
#define KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/srv/detail/read_pkg_config_file__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace srv
{

namespace builder
{

class Init_ReadPkgConfigFile_Request_path
{
public:
  explicit Init_ReadPkgConfigFile_Request_path(::kalman_interfaces::srv::ReadPkgConfigFile_Request & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::srv::ReadPkgConfigFile_Request path(::kalman_interfaces::srv::ReadPkgConfigFile_Request::_path_type arg)
  {
    msg_.path = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::srv::ReadPkgConfigFile_Request msg_;
};

class Init_ReadPkgConfigFile_Request_pkg
{
public:
  Init_ReadPkgConfigFile_Request_pkg()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ReadPkgConfigFile_Request_path pkg(::kalman_interfaces::srv::ReadPkgConfigFile_Request::_pkg_type arg)
  {
    msg_.pkg = std::move(arg);
    return Init_ReadPkgConfigFile_Request_path(msg_);
  }

private:
  ::kalman_interfaces::srv::ReadPkgConfigFile_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::srv::ReadPkgConfigFile_Request>()
{
  return kalman_interfaces::srv::builder::Init_ReadPkgConfigFile_Request_pkg();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace srv
{

namespace builder
{

class Init_ReadPkgConfigFile_Response_success
{
public:
  explicit Init_ReadPkgConfigFile_Response_success(::kalman_interfaces::srv::ReadPkgConfigFile_Response & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::srv::ReadPkgConfigFile_Response success(::kalman_interfaces::srv::ReadPkgConfigFile_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::srv::ReadPkgConfigFile_Response msg_;
};

class Init_ReadPkgConfigFile_Response_content
{
public:
  Init_ReadPkgConfigFile_Response_content()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ReadPkgConfigFile_Response_success content(::kalman_interfaces::srv::ReadPkgConfigFile_Response::_content_type arg)
  {
    msg_.content = std::move(arg);
    return Init_ReadPkgConfigFile_Response_success(msg_);
  }

private:
  ::kalman_interfaces::srv::ReadPkgConfigFile_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::srv::ReadPkgConfigFile_Response>()
{
  return kalman_interfaces::srv::builder::Init_ReadPkgConfigFile_Response_content();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__BUILDER_HPP_

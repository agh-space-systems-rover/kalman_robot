// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from kalman_interfaces:msg/InstanceContour.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "kalman_interfaces/msg/detail/instance_contour__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace kalman_interfaces
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void InstanceContour_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) kalman_interfaces::msg::InstanceContour(_init);
}

void InstanceContour_fini_function(void * message_memory)
{
  auto typed_message = static_cast<kalman_interfaces::msg::InstanceContour *>(message_memory);
  typed_message->~InstanceContour();
}

size_t size_function__InstanceContour__points(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<kalman_interfaces::msg::PixelPoint> *>(untyped_member);
  return member->size();
}

const void * get_const_function__InstanceContour__points(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<kalman_interfaces::msg::PixelPoint> *>(untyped_member);
  return &member[index];
}

void * get_function__InstanceContour__points(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<kalman_interfaces::msg::PixelPoint> *>(untyped_member);
  return &member[index];
}

void fetch_function__InstanceContour__points(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const kalman_interfaces::msg::PixelPoint *>(
    get_const_function__InstanceContour__points(untyped_member, index));
  auto & value = *reinterpret_cast<kalman_interfaces::msg::PixelPoint *>(untyped_value);
  value = item;
}

void assign_function__InstanceContour__points(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<kalman_interfaces::msg::PixelPoint *>(
    get_function__InstanceContour__points(untyped_member, index));
  const auto & value = *reinterpret_cast<const kalman_interfaces::msg::PixelPoint *>(untyped_value);
  item = value;
}

void resize_function__InstanceContour__points(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<kalman_interfaces::msg::PixelPoint> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember InstanceContour_message_member_array[4] = {
  {
    "id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::msg::InstanceContour, id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "class_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::msg::InstanceContour, class_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "score",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::msg::InstanceContour, score),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "points",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<kalman_interfaces::msg::PixelPoint>(),  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces::msg::InstanceContour, points),  // bytes offset in struct
    nullptr,  // default value
    size_function__InstanceContour__points,  // size() function pointer
    get_const_function__InstanceContour__points,  // get_const(index) function pointer
    get_function__InstanceContour__points,  // get(index) function pointer
    fetch_function__InstanceContour__points,  // fetch(index, &value) function pointer
    assign_function__InstanceContour__points,  // assign(index, value) function pointer
    resize_function__InstanceContour__points  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers InstanceContour_message_members = {
  "kalman_interfaces::msg",  // message namespace
  "InstanceContour",  // message name
  4,  // number of fields
  sizeof(kalman_interfaces::msg::InstanceContour),
  InstanceContour_message_member_array,  // message members
  InstanceContour_init_function,  // function to initialize message memory (memory has to be allocated)
  InstanceContour_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t InstanceContour_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &InstanceContour_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace kalman_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::msg::InstanceContour>()
{
  return &::kalman_interfaces::msg::rosidl_typesupport_introspection_cpp::InstanceContour_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, msg, InstanceContour)() {
  return &::kalman_interfaces::msg::rosidl_typesupport_introspection_cpp::InstanceContour_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

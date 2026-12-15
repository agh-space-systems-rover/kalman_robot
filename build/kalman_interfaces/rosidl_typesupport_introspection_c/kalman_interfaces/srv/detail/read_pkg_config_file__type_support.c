// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "kalman_interfaces/srv/detail/read_pkg_config_file__rosidl_typesupport_introspection_c.h"
#include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "kalman_interfaces/srv/detail/read_pkg_config_file__functions.h"
#include "kalman_interfaces/srv/detail/read_pkg_config_file__struct.h"


// Include directives for member types
// Member `pkg`
// Member `path`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__srv__ReadPkgConfigFile_Request__init(message_memory);
}

void kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_fini_function(void * message_memory)
{
  kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_member_array[2] = {
  {
    "pkg",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__srv__ReadPkgConfigFile_Request, pkg),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "path",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__srv__ReadPkgConfigFile_Request, path),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_members = {
  "kalman_interfaces__srv",  // message namespace
  "ReadPkgConfigFile_Request",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request),
  kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_member_array,  // message members
  kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_type_support_handle = {
  0,
  &kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Request)() {
  if (!kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__srv__ReadPkgConfigFile_Request__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "kalman_interfaces/srv/detail/read_pkg_config_file__rosidl_typesupport_introspection_c.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "kalman_interfaces/srv/detail/read_pkg_config_file__functions.h"
// already included above
// #include "kalman_interfaces/srv/detail/read_pkg_config_file__struct.h"


// Include directives for member types
// Member `content`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  kalman_interfaces__srv__ReadPkgConfigFile_Response__init(message_memory);
}

void kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_fini_function(void * message_memory)
{
  kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_member_array[2] = {
  {
    "content",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__srv__ReadPkgConfigFile_Response, content),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "success",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(kalman_interfaces__srv__ReadPkgConfigFile_Response, success),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_members = {
  "kalman_interfaces__srv",  // message namespace
  "ReadPkgConfigFile_Response",  // message name
  2,  // number of fields
  sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response),
  kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_member_array,  // message members
  kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_type_support_handle = {
  0,
  &kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Response)() {
  if (!kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_type_support_handle.typesupport_identifier) {
    kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &kalman_interfaces__srv__ReadPkgConfigFile_Response__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "kalman_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "kalman_interfaces/srv/detail/read_pkg_config_file__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_members = {
  "kalman_interfaces__srv",  // service namespace
  "ReadPkgConfigFile",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Request_message_type_support_handle,
  NULL  // response message
  // kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_Response_message_type_support_handle
};

static rosidl_service_type_support_t kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_type_support_handle = {
  0,
  &kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_kalman_interfaces
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile)() {
  if (!kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_type_support_handle.typesupport_identifier) {
    kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, kalman_interfaces, srv, ReadPkgConfigFile_Response)()->data;
  }

  return &kalman_interfaces__srv__detail__read_pkg_config_file__rosidl_typesupport_introspection_c__ReadPkgConfigFile_service_type_support_handle;
}

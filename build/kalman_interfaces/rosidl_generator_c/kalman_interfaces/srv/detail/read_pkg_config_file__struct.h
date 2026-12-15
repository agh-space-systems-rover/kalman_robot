// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_H_
#define KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'pkg'
// Member 'path'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/ReadPkgConfigFile in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__ReadPkgConfigFile_Request
{
  rosidl_runtime_c__String pkg;
  rosidl_runtime_c__String path;
} kalman_interfaces__srv__ReadPkgConfigFile_Request;

// Struct for a sequence of kalman_interfaces__srv__ReadPkgConfigFile_Request.
typedef struct kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence
{
  kalman_interfaces__srv__ReadPkgConfigFile_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'content'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/ReadPkgConfigFile in the package kalman_interfaces.
typedef struct kalman_interfaces__srv__ReadPkgConfigFile_Response
{
  rosidl_runtime_c__String content;
  bool success;
} kalman_interfaces__srv__ReadPkgConfigFile_Response;

// Struct for a sequence of kalman_interfaces__srv__ReadPkgConfigFile_Response.
typedef struct kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence
{
  kalman_interfaces__srv__ReadPkgConfigFile_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__SRV__DETAIL__READ_PKG_CONFIG_FILE__STRUCT_H_

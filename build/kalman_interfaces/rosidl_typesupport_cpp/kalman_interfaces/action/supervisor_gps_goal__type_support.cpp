// generated from rosidl_typesupport_cpp/resource/idl__type_support.cpp.em
// with input from kalman_interfaces:action/SupervisorGpsGoal.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
#include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
#include "rosidl_typesupport_cpp/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_Goal_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_Goal_type_support_ids_t;

static const _SupervisorGpsGoal_Goal_type_support_ids_t _SupervisorGpsGoal_Goal_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_Goal_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_Goal_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_Goal_type_support_symbol_names_t _SupervisorGpsGoal_Goal_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_Goal)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_Goal)),
  }
};

typedef struct _SupervisorGpsGoal_Goal_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_Goal_type_support_data_t;

static _SupervisorGpsGoal_Goal_type_support_data_t _SupervisorGpsGoal_Goal_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_Goal_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_Goal_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_Goal_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_Goal_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_Goal_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_Goal_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Goal>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_Goal_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_Goal)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Goal>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_Result_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_Result_type_support_ids_t;

static const _SupervisorGpsGoal_Result_type_support_ids_t _SupervisorGpsGoal_Result_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_Result_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_Result_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_Result_type_support_symbol_names_t _SupervisorGpsGoal_Result_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_Result)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_Result)),
  }
};

typedef struct _SupervisorGpsGoal_Result_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_Result_type_support_data_t;

static _SupervisorGpsGoal_Result_type_support_data_t _SupervisorGpsGoal_Result_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_Result_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_Result_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_Result_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_Result_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_Result_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_Result_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Result>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_Result_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_Result)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Result>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_Feedback_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_Feedback_type_support_ids_t;

static const _SupervisorGpsGoal_Feedback_type_support_ids_t _SupervisorGpsGoal_Feedback_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_Feedback_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_Feedback_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_Feedback_type_support_symbol_names_t _SupervisorGpsGoal_Feedback_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_Feedback)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_Feedback)),
  }
};

typedef struct _SupervisorGpsGoal_Feedback_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_Feedback_type_support_data_t;

static _SupervisorGpsGoal_Feedback_type_support_data_t _SupervisorGpsGoal_Feedback_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_Feedback_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_Feedback_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_Feedback_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_Feedback_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_Feedback_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_Feedback_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Feedback>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_Feedback_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_Feedback)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_Feedback>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_SendGoal_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_SendGoal_Request_type_support_ids_t;

static const _SupervisorGpsGoal_SendGoal_Request_type_support_ids_t _SupervisorGpsGoal_SendGoal_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_SendGoal_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_SendGoal_Request_type_support_symbol_names_t _SupervisorGpsGoal_SendGoal_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Request)),
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_Request_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_SendGoal_Request_type_support_data_t;

static _SupervisorGpsGoal_SendGoal_Request_type_support_data_t _SupervisorGpsGoal_SendGoal_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_SendGoal_Request_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_SendGoal_Request_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_SendGoal_Request_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_SendGoal_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_SendGoal_Request_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_SendGoal_Request_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal_Request>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_SendGoal_Request_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Request)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal_Request>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_SendGoal_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_SendGoal_Response_type_support_ids_t;

static const _SupervisorGpsGoal_SendGoal_Response_type_support_ids_t _SupervisorGpsGoal_SendGoal_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_SendGoal_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_SendGoal_Response_type_support_symbol_names_t _SupervisorGpsGoal_SendGoal_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Response)),
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_Response_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_SendGoal_Response_type_support_data_t;

static _SupervisorGpsGoal_SendGoal_Response_type_support_data_t _SupervisorGpsGoal_SendGoal_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_SendGoal_Response_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_SendGoal_Response_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_SendGoal_Response_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_SendGoal_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_SendGoal_Response_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_SendGoal_Response_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal_Response>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_SendGoal_Response_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal_Response)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal_Response>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/service_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_SendGoal_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_SendGoal_type_support_ids_t;

static const _SupervisorGpsGoal_SendGoal_type_support_ids_t _SupervisorGpsGoal_SendGoal_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_SendGoal_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_SendGoal_type_support_symbol_names_t _SupervisorGpsGoal_SendGoal_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal)),
  }
};

typedef struct _SupervisorGpsGoal_SendGoal_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_SendGoal_type_support_data_t;

static _SupervisorGpsGoal_SendGoal_type_support_data_t _SupervisorGpsGoal_SendGoal_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_SendGoal_service_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_SendGoal_service_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_SendGoal_service_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_SendGoal_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t SupervisorGpsGoal_SendGoal_service_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_SendGoal_service_typesupport_map),
  ::rosidl_typesupport_cpp::get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_SendGoal_service_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_SendGoal)() {
  return ::rosidl_typesupport_cpp::get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_SendGoal>();
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_GetResult_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_GetResult_Request_type_support_ids_t;

static const _SupervisorGpsGoal_GetResult_Request_type_support_ids_t _SupervisorGpsGoal_GetResult_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_GetResult_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_GetResult_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_GetResult_Request_type_support_symbol_names_t _SupervisorGpsGoal_GetResult_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Request)),
  }
};

typedef struct _SupervisorGpsGoal_GetResult_Request_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_GetResult_Request_type_support_data_t;

static _SupervisorGpsGoal_GetResult_Request_type_support_data_t _SupervisorGpsGoal_GetResult_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_GetResult_Request_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_GetResult_Request_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_GetResult_Request_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_GetResult_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_GetResult_Request_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_GetResult_Request_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult_Request>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_GetResult_Request_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Request)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult_Request>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_GetResult_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_GetResult_Response_type_support_ids_t;

static const _SupervisorGpsGoal_GetResult_Response_type_support_ids_t _SupervisorGpsGoal_GetResult_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_GetResult_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_GetResult_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_GetResult_Response_type_support_symbol_names_t _SupervisorGpsGoal_GetResult_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Response)),
  }
};

typedef struct _SupervisorGpsGoal_GetResult_Response_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_GetResult_Response_type_support_data_t;

static _SupervisorGpsGoal_GetResult_Response_type_support_data_t _SupervisorGpsGoal_GetResult_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_GetResult_Response_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_GetResult_Response_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_GetResult_Response_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_GetResult_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_GetResult_Response_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_GetResult_Response_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult_Response>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_GetResult_Response_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult_Response)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult_Response>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/service_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_GetResult_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_GetResult_type_support_ids_t;

static const _SupervisorGpsGoal_GetResult_type_support_ids_t _SupervisorGpsGoal_GetResult_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_GetResult_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_GetResult_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_GetResult_type_support_symbol_names_t _SupervisorGpsGoal_GetResult_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult)),
  }
};

typedef struct _SupervisorGpsGoal_GetResult_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_GetResult_type_support_data_t;

static _SupervisorGpsGoal_GetResult_type_support_data_t _SupervisorGpsGoal_GetResult_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_GetResult_service_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_GetResult_service_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_GetResult_service_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_GetResult_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t SupervisorGpsGoal_GetResult_service_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_GetResult_service_typesupport_map),
  ::rosidl_typesupport_cpp::get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_GetResult_service_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_GetResult)() {
  return ::rosidl_typesupport_cpp::get_service_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_GetResult>();
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

typedef struct _SupervisorGpsGoal_FeedbackMessage_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SupervisorGpsGoal_FeedbackMessage_type_support_ids_t;

static const _SupervisorGpsGoal_FeedbackMessage_type_support_ids_t _SupervisorGpsGoal_FeedbackMessage_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SupervisorGpsGoal_FeedbackMessage_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SupervisorGpsGoal_FeedbackMessage_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SupervisorGpsGoal_FeedbackMessage_type_support_symbol_names_t _SupervisorGpsGoal_FeedbackMessage_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, kalman_interfaces, action, SupervisorGpsGoal_FeedbackMessage)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, kalman_interfaces, action, SupervisorGpsGoal_FeedbackMessage)),
  }
};

typedef struct _SupervisorGpsGoal_FeedbackMessage_type_support_data_t
{
  void * data[2];
} _SupervisorGpsGoal_FeedbackMessage_type_support_data_t;

static _SupervisorGpsGoal_FeedbackMessage_type_support_data_t _SupervisorGpsGoal_FeedbackMessage_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SupervisorGpsGoal_FeedbackMessage_message_typesupport_map = {
  2,
  "kalman_interfaces",
  &_SupervisorGpsGoal_FeedbackMessage_message_typesupport_ids.typesupport_identifier[0],
  &_SupervisorGpsGoal_FeedbackMessage_message_typesupport_symbol_names.symbol_name[0],
  &_SupervisorGpsGoal_FeedbackMessage_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SupervisorGpsGoal_FeedbackMessage_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SupervisorGpsGoal_FeedbackMessage_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_FeedbackMessage>()
{
  return &::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_FeedbackMessage_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal_FeedbackMessage)() {
  return get_message_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal_FeedbackMessage>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

#include "action_msgs/msg/goal_status_array.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_goal__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_typesupport_cpp/action_type_support.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_cpp/service_type_support.hpp"

namespace kalman_interfaces
{

namespace action
{

namespace rosidl_typesupport_cpp
{

static rosidl_action_type_support_t SupervisorGpsGoal_action_type_support_handle = {
  NULL, NULL, NULL, NULL, NULL};

}  // namespace rosidl_typesupport_cpp

}  // namespace action

}  // namespace kalman_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_action_type_support_t *
get_action_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal>()
{
  using ::kalman_interfaces::action::rosidl_typesupport_cpp::SupervisorGpsGoal_action_type_support_handle;
  // Thread-safe by always writing the same values to the static struct
  SupervisorGpsGoal_action_type_support_handle.goal_service_type_support = get_service_type_support_handle<::kalman_interfaces::action::SupervisorGpsGoal::Impl::SendGoalService>();
  SupervisorGpsGoal_action_type_support_handle.result_service_type_support = get_service_type_support_handle<::kalman_interfaces::action::SupervisorGpsGoal::Impl::GetResultService>();
  SupervisorGpsGoal_action_type_support_handle.cancel_service_type_support = get_service_type_support_handle<::kalman_interfaces::action::SupervisorGpsGoal::Impl::CancelGoalService>();
  SupervisorGpsGoal_action_type_support_handle.feedback_message_type_support = get_message_type_support_handle<::kalman_interfaces::action::SupervisorGpsGoal::Impl::FeedbackMessage>();
  SupervisorGpsGoal_action_type_support_handle.status_message_type_support = get_message_type_support_handle<::kalman_interfaces::action::SupervisorGpsGoal::Impl::GoalStatusMessage>();
  return &SupervisorGpsGoal_action_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_action_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__ACTION_SYMBOL_NAME(rosidl_typesupport_cpp, kalman_interfaces, action, SupervisorGpsGoal)() {
  return ::rosidl_typesupport_cpp::get_action_type_support_handle<kalman_interfaces::action::SupervisorGpsGoal>();
}

#ifdef __cplusplus
}
#endif

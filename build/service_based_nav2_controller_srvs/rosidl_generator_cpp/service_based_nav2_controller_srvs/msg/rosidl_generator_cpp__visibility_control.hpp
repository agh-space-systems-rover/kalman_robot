// generated from rosidl_generator_cpp/resource/rosidl_generator_cpp__visibility_control.hpp.in
// generated code does not contain a copyright notice

#ifndef SERVICE_BASED_NAV2_CONTROLLER_SRVS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_
#define SERVICE_BASED_NAV2_CONTROLLER_SRVS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_

#ifdef __cplusplus
extern "C"
{
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define ROSIDL_GENERATOR_CPP_EXPORT_service_based_nav2_controller_srvs __attribute__ ((dllexport))
    #define ROSIDL_GENERATOR_CPP_IMPORT_service_based_nav2_controller_srvs __attribute__ ((dllimport))
  #else
    #define ROSIDL_GENERATOR_CPP_EXPORT_service_based_nav2_controller_srvs __declspec(dllexport)
    #define ROSIDL_GENERATOR_CPP_IMPORT_service_based_nav2_controller_srvs __declspec(dllimport)
  #endif
  #ifdef ROSIDL_GENERATOR_CPP_BUILDING_DLL_service_based_nav2_controller_srvs
    #define ROSIDL_GENERATOR_CPP_PUBLIC_service_based_nav2_controller_srvs ROSIDL_GENERATOR_CPP_EXPORT_service_based_nav2_controller_srvs
  #else
    #define ROSIDL_GENERATOR_CPP_PUBLIC_service_based_nav2_controller_srvs ROSIDL_GENERATOR_CPP_IMPORT_service_based_nav2_controller_srvs
  #endif
#else
  #define ROSIDL_GENERATOR_CPP_EXPORT_service_based_nav2_controller_srvs __attribute__ ((visibility("default")))
  #define ROSIDL_GENERATOR_CPP_IMPORT_service_based_nav2_controller_srvs
  #if __GNUC__ >= 4
    #define ROSIDL_GENERATOR_CPP_PUBLIC_service_based_nav2_controller_srvs __attribute__ ((visibility("default")))
  #else
    #define ROSIDL_GENERATOR_CPP_PUBLIC_service_based_nav2_controller_srvs
  #endif
#endif

#ifdef __cplusplus
}
#endif

#endif  // SERVICE_BASED_NAV2_CONTROLLER_SRVS__MSG__ROSIDL_GENERATOR_CPP__VISIBILITY_CONTROL_HPP_

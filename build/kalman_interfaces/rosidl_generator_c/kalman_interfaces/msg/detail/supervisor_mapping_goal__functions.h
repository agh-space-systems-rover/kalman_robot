// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from kalman_interfaces:msg/SupervisorMappingGoal.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__FUNCTIONS_H_
#define KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "kalman_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "kalman_interfaces/msg/detail/supervisor_mapping_goal__struct.h"

/// Initialize msg/SupervisorMappingGoal message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__msg__SupervisorMappingGoal
 * )) before or use
 * kalman_interfaces__msg__SupervisorMappingGoal__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__init(kalman_interfaces__msg__SupervisorMappingGoal * msg);

/// Finalize msg/SupervisorMappingGoal message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__msg__SupervisorMappingGoal__fini(kalman_interfaces__msg__SupervisorMappingGoal * msg);

/// Create msg/SupervisorMappingGoal message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__msg__SupervisorMappingGoal__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__msg__SupervisorMappingGoal *
kalman_interfaces__msg__SupervisorMappingGoal__create();

/// Destroy msg/SupervisorMappingGoal message.
/**
 * It calls
 * kalman_interfaces__msg__SupervisorMappingGoal__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__msg__SupervisorMappingGoal__destroy(kalman_interfaces__msg__SupervisorMappingGoal * msg);

/// Check for msg/SupervisorMappingGoal message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__are_equal(const kalman_interfaces__msg__SupervisorMappingGoal * lhs, const kalman_interfaces__msg__SupervisorMappingGoal * rhs);

/// Copy a msg/SupervisorMappingGoal message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__copy(
  const kalman_interfaces__msg__SupervisorMappingGoal * input,
  kalman_interfaces__msg__SupervisorMappingGoal * output);

/// Initialize array of msg/SupervisorMappingGoal messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__msg__SupervisorMappingGoal__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__init(kalman_interfaces__msg__SupervisorMappingGoal__Sequence * array, size_t size);

/// Finalize array of msg/SupervisorMappingGoal messages.
/**
 * It calls
 * kalman_interfaces__msg__SupervisorMappingGoal__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__fini(kalman_interfaces__msg__SupervisorMappingGoal__Sequence * array);

/// Create array of msg/SupervisorMappingGoal messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__msg__SupervisorMappingGoal__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__msg__SupervisorMappingGoal__Sequence *
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__create(size_t size);

/// Destroy array of msg/SupervisorMappingGoal messages.
/**
 * It calls
 * kalman_interfaces__msg__SupervisorMappingGoal__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__destroy(kalman_interfaces__msg__SupervisorMappingGoal__Sequence * array);

/// Check for msg/SupervisorMappingGoal message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__are_equal(const kalman_interfaces__msg__SupervisorMappingGoal__Sequence * lhs, const kalman_interfaces__msg__SupervisorMappingGoal__Sequence * rhs);

/// Copy an array of msg/SupervisorMappingGoal messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__msg__SupervisorMappingGoal__Sequence__copy(
  const kalman_interfaces__msg__SupervisorMappingGoal__Sequence * input,
  kalman_interfaces__msg__SupervisorMappingGoal__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__MSG__DETAIL__SUPERVISOR_MAPPING_GOAL__FUNCTIONS_H_

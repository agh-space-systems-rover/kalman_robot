// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from kalman_interfaces:action/SupervisorGpsArUcoSearch.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__FUNCTIONS_H_
#define KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "kalman_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "kalman_interfaces/action/detail/supervisor_gps_ar_uco_search__struct.h"

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Result * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request *
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response *
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request *
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response *
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence * output);

/// Initialize action/SupervisorGpsArUcoSearch message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage
 * )) before or use
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * msg);

/// Finalize action/SupervisorGpsArUcoSearch message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * msg);

/// Create action/SupervisorGpsArUcoSearch message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage *
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__create();

/// Destroy action/SupervisorGpsArUcoSearch message.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * msg);

/// Check for action/SupervisorGpsArUcoSearch message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * rhs);

/// Copy a action/SupervisorGpsArUcoSearch message.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage * output);

/// Initialize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the number of elements and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__init(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * array, size_t size);

/// Finalize array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__fini(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * array);

/// Create array of action/SupervisorGpsArUcoSearch messages.
/**
 * It allocates the memory for the array and calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence *
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__create(size_t size);

/// Destroy array of action/SupervisorGpsArUcoSearch messages.
/**
 * It calls
 * kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
void
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__destroy(kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * array);

/// Check for action/SupervisorGpsArUcoSearch message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_kalman_interfaces
bool
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * rhs);

/// Copy an array of action/SupervisorGpsArUcoSearch messages.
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
kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * input,
  kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // KALMAN_INTERFACES__ACTION__DETAIL__SUPERVISOR_GPS_AR_UCO_SEARCH__FUNCTIONS_H_

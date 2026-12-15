// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/srv/detail/read_pkg_config_file__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `pkg`
// Member `path`
#include "rosidl_runtime_c/string_functions.h"

bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__init(kalman_interfaces__srv__ReadPkgConfigFile_Request * msg)
{
  if (!msg) {
    return false;
  }
  // pkg
  if (!rosidl_runtime_c__String__init(&msg->pkg)) {
    kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(msg);
    return false;
  }
  // path
  if (!rosidl_runtime_c__String__init(&msg->path)) {
    kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(kalman_interfaces__srv__ReadPkgConfigFile_Request * msg)
{
  if (!msg) {
    return;
  }
  // pkg
  rosidl_runtime_c__String__fini(&msg->pkg);
  // path
  rosidl_runtime_c__String__fini(&msg->path);
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__are_equal(const kalman_interfaces__srv__ReadPkgConfigFile_Request * lhs, const kalman_interfaces__srv__ReadPkgConfigFile_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // pkg
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->pkg), &(rhs->pkg)))
  {
    return false;
  }
  // path
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->path), &(rhs->path)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__copy(
  const kalman_interfaces__srv__ReadPkgConfigFile_Request * input,
  kalman_interfaces__srv__ReadPkgConfigFile_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // pkg
  if (!rosidl_runtime_c__String__copy(
      &(input->pkg), &(output->pkg)))
  {
    return false;
  }
  // path
  if (!rosidl_runtime_c__String__copy(
      &(input->path), &(output->path)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__srv__ReadPkgConfigFile_Request *
kalman_interfaces__srv__ReadPkgConfigFile_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Request * msg = (kalman_interfaces__srv__ReadPkgConfigFile_Request *)allocator.allocate(sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request));
  bool success = kalman_interfaces__srv__ReadPkgConfigFile_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Request__destroy(kalman_interfaces__srv__ReadPkgConfigFile_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__init(kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Request * data = NULL;

  if (size) {
    data = (kalman_interfaces__srv__ReadPkgConfigFile_Request *)allocator.zero_allocate(size, sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__srv__ReadPkgConfigFile_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__fini(kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence *
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * array = (kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence *)allocator.allocate(sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__destroy(kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__are_equal(const kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * lhs, const kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__srv__ReadPkgConfigFile_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__copy(
  const kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * input,
  kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__srv__ReadPkgConfigFile_Request * data =
      (kalman_interfaces__srv__ReadPkgConfigFile_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__srv__ReadPkgConfigFile_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__srv__ReadPkgConfigFile_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__srv__ReadPkgConfigFile_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `content`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__init(kalman_interfaces__srv__ReadPkgConfigFile_Response * msg)
{
  if (!msg) {
    return false;
  }
  // content
  if (!rosidl_runtime_c__String__init(&msg->content)) {
    kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(msg);
    return false;
  }
  // success
  return true;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(kalman_interfaces__srv__ReadPkgConfigFile_Response * msg)
{
  if (!msg) {
    return;
  }
  // content
  rosidl_runtime_c__String__fini(&msg->content);
  // success
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__are_equal(const kalman_interfaces__srv__ReadPkgConfigFile_Response * lhs, const kalman_interfaces__srv__ReadPkgConfigFile_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // content
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->content), &(rhs->content)))
  {
    return false;
  }
  // success
  if (lhs->success != rhs->success) {
    return false;
  }
  return true;
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__copy(
  const kalman_interfaces__srv__ReadPkgConfigFile_Response * input,
  kalman_interfaces__srv__ReadPkgConfigFile_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // content
  if (!rosidl_runtime_c__String__copy(
      &(input->content), &(output->content)))
  {
    return false;
  }
  // success
  output->success = input->success;
  return true;
}

kalman_interfaces__srv__ReadPkgConfigFile_Response *
kalman_interfaces__srv__ReadPkgConfigFile_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Response * msg = (kalman_interfaces__srv__ReadPkgConfigFile_Response *)allocator.allocate(sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response));
  bool success = kalman_interfaces__srv__ReadPkgConfigFile_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Response__destroy(kalman_interfaces__srv__ReadPkgConfigFile_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__init(kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Response * data = NULL;

  if (size) {
    data = (kalman_interfaces__srv__ReadPkgConfigFile_Response *)allocator.zero_allocate(size, sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__srv__ReadPkgConfigFile_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__fini(kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence *
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * array = (kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence *)allocator.allocate(sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__destroy(kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__are_equal(const kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * lhs, const kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__srv__ReadPkgConfigFile_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__copy(
  const kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * input,
  kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__srv__ReadPkgConfigFile_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__srv__ReadPkgConfigFile_Response * data =
      (kalman_interfaces__srv__ReadPkgConfigFile_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__srv__ReadPkgConfigFile_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__srv__ReadPkgConfigFile_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__srv__ReadPkgConfigFile_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}

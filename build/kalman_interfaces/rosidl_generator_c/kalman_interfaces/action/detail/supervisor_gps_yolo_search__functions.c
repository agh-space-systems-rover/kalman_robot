// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from kalman_interfaces:action/SupervisorGpsYoloSearch.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `initial_location`
#include "geographic_msgs/msg/detail/geo_point__functions.h"
// Member `object_class`
#include "rosidl_runtime_c/string_functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * msg)
{
  if (!msg) {
    return false;
  }
  // initial_location
  if (!geographic_msgs__msg__GeoPoint__init(&msg->initial_location)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(msg);
    return false;
  }
  // object_class
  if (!rosidl_runtime_c__String__init(&msg->object_class)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * msg)
{
  if (!msg) {
    return;
  }
  // initial_location
  geographic_msgs__msg__GeoPoint__fini(&msg->initial_location);
  // object_class
  rosidl_runtime_c__String__fini(&msg->object_class);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // initial_location
  if (!geographic_msgs__msg__GeoPoint__are_equal(
      &(lhs->initial_location), &(rhs->initial_location)))
  {
    return false;
  }
  // object_class
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->object_class), &(rhs->object_class)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * output)
{
  if (!input || !output) {
    return false;
  }
  // initial_location
  if (!geographic_msgs__msg__GeoPoint__copy(
      &(input->initial_location), &(output->initial_location)))
  {
    return false;
  }
  // object_class
  if (!rosidl_runtime_c__String__copy(
      &(input->object_class), &(output->object_class)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_Goal *
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_Goal *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_Goal *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Goal);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_Goal * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_Goal *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Result * msg)
{
  if (!msg) {
    return false;
  }
  // structure_needs_at_least_one_member
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Result * msg)
{
  if (!msg) {
    return;
  }
  // structure_needs_at_least_one_member
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Result * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Result * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // structure_needs_at_least_one_member
  if (lhs->structure_needs_at_least_one_member != rhs->structure_needs_at_least_one_member) {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Result * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result * output)
{
  if (!input || !output) {
    return false;
  }
  // structure_needs_at_least_one_member
  output->structure_needs_at_least_one_member = input->structure_needs_at_least_one_member;
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_Result *
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_Result *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Result), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Result));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Result * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_Result *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Result), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Result);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_Result * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_Result *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `state`
// already included above
// #include "rosidl_runtime_c/string_functions.h"
// Member `object_location`
// already included above
// #include "geographic_msgs/msg/detail/geo_point__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * msg)
{
  if (!msg) {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__init(&msg->state)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(msg);
    return false;
  }
  // object_found
  // object_location
  if (!geographic_msgs__msg__GeoPoint__init(&msg->object_location)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * msg)
{
  if (!msg) {
    return;
  }
  // state
  rosidl_runtime_c__String__fini(&msg->state);
  // object_found
  // object_location
  geographic_msgs__msg__GeoPoint__fini(&msg->object_location);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->state), &(rhs->state)))
  {
    return false;
  }
  // object_found
  if (lhs->object_found != rhs->object_found) {
    return false;
  }
  // object_location
  if (!geographic_msgs__msg__GeoPoint__are_equal(
      &(lhs->object_location), &(rhs->object_location)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * output)
{
  if (!input || !output) {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__copy(
      &(input->state), &(output->state)))
  {
    return false;
  }
  // object_found
  output->object_found = input->object_found;
  // object_location
  if (!geographic_msgs__msg__GeoPoint__copy(
      &(input->object_location), &(output->object_location)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback *
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `goal_id`
#include "unique_identifier_msgs/msg/detail/uuid__functions.h"
// Member `goal`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * msg)
{
  if (!msg) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__init(&msg->goal_id)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(msg);
    return false;
  }
  // goal
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(&msg->goal)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * msg)
{
  if (!msg) {
    return;
  }
  // goal_id
  unique_identifier_msgs__msg__UUID__fini(&msg->goal_id);
  // goal
  kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__fini(&msg->goal);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__are_equal(
      &(lhs->goal_id), &(rhs->goal_id)))
  {
    return false;
  }
  // goal
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__are_equal(
      &(lhs->goal), &(rhs->goal)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__copy(
      &(input->goal_id), &(output->goal_id)))
  {
    return false;
  }
  // goal
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__copy(
      &(input->goal), &(output->goal)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request *
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `stamp`
#include "builtin_interfaces/msg/detail/time__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * msg)
{
  if (!msg) {
    return false;
  }
  // accepted
  // stamp
  if (!builtin_interfaces__msg__Time__init(&msg->stamp)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * msg)
{
  if (!msg) {
    return;
  }
  // accepted
  // stamp
  builtin_interfaces__msg__Time__fini(&msg->stamp);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // accepted
  if (lhs->accepted != rhs->accepted) {
    return false;
  }
  // stamp
  if (!builtin_interfaces__msg__Time__are_equal(
      &(lhs->stamp), &(rhs->stamp)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // accepted
  output->accepted = input->accepted;
  // stamp
  if (!builtin_interfaces__msg__Time__copy(
      &(input->stamp), &(output->stamp)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response *
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * msg)
{
  if (!msg) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__init(&msg->goal_id)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * msg)
{
  if (!msg) {
    return;
  }
  // goal_id
  unique_identifier_msgs__msg__UUID__fini(&msg->goal_id);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__are_equal(
      &(lhs->goal_id), &(rhs->goal_id)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__copy(
      &(input->goal_id), &(output->goal_id)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request *
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `result`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * msg)
{
  if (!msg) {
    return false;
  }
  // status
  // result
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(&msg->result)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * msg)
{
  if (!msg) {
    return;
  }
  // status
  // result
  kalman_interfaces__action__SupervisorGpsYoloSearch_Result__fini(&msg->result);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // status
  if (lhs->status != rhs->status) {
    return false;
  }
  // result
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__are_equal(
      &(lhs->result), &(rhs->result)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // status
  output->status = input->status;
  // result
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Result__copy(
      &(input->result), &(output->result)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response *
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `goal_id`
// already included above
// #include "unique_identifier_msgs/msg/detail/uuid__functions.h"
// Member `feedback`
// already included above
// #include "kalman_interfaces/action/detail/supervisor_gps_yolo_search__functions.h"

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * msg)
{
  if (!msg) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__init(&msg->goal_id)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(msg);
    return false;
  }
  // feedback
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(&msg->feedback)) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(msg);
    return false;
  }
  return true;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * msg)
{
  if (!msg) {
    return;
  }
  // goal_id
  unique_identifier_msgs__msg__UUID__fini(&msg->goal_id);
  // feedback
  kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__fini(&msg->feedback);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__are_equal(
      &(lhs->goal_id), &(rhs->goal_id)))
  {
    return false;
  }
  // feedback
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__are_equal(
      &(lhs->feedback), &(rhs->feedback)))
  {
    return false;
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * output)
{
  if (!input || !output) {
    return false;
  }
  // goal_id
  if (!unique_identifier_msgs__msg__UUID__copy(
      &(input->goal_id), &(output->goal_id)))
  {
    return false;
  }
  // feedback
  if (!kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__copy(
      &(input->feedback), &(output->feedback)))
  {
    return false;
  }
  return true;
}

kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage *
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * msg = (kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage));
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__init(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * data = NULL;

  if (size) {
    data = (kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage *)allocator.zero_allocate(size, sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(&data[i - 1]);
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
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__fini(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * array)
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
      kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(&array->data[i]);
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

kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence *
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * array = (kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence *)allocator.allocate(sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__destroy(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__are_equal(const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * lhs, const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__copy(
  const kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * input,
  kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage * data =
      (kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}

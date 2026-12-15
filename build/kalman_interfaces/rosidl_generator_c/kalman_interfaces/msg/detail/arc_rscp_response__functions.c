// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from kalman_interfaces:msg/ArcRscpResponse.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/arc_rscp_response__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `message`
#include "rosidl_runtime_c/string_functions.h"

bool
kalman_interfaces__msg__ArcRscpResponse__init(kalman_interfaces__msg__ArcRscpResponse * msg)
{
  if (!msg) {
    return false;
  }
  // type
  // latitude
  // longitude
  // altitude
  // distance
  // message
  if (!rosidl_runtime_c__String__init(&msg->message)) {
    kalman_interfaces__msg__ArcRscpResponse__fini(msg);
    return false;
  }
  // rover_state
  // heading
  // voltage
  // current
  // state_of_charge
  return true;
}

void
kalman_interfaces__msg__ArcRscpResponse__fini(kalman_interfaces__msg__ArcRscpResponse * msg)
{
  if (!msg) {
    return;
  }
  // type
  // latitude
  // longitude
  // altitude
  // distance
  // message
  rosidl_runtime_c__String__fini(&msg->message);
  // rover_state
  // heading
  // voltage
  // current
  // state_of_charge
}

bool
kalman_interfaces__msg__ArcRscpResponse__are_equal(const kalman_interfaces__msg__ArcRscpResponse * lhs, const kalman_interfaces__msg__ArcRscpResponse * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // type
  if (lhs->type != rhs->type) {
    return false;
  }
  // latitude
  if (lhs->latitude != rhs->latitude) {
    return false;
  }
  // longitude
  if (lhs->longitude != rhs->longitude) {
    return false;
  }
  // altitude
  if (lhs->altitude != rhs->altitude) {
    return false;
  }
  // distance
  if (lhs->distance != rhs->distance) {
    return false;
  }
  // message
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->message), &(rhs->message)))
  {
    return false;
  }
  // rover_state
  if (lhs->rover_state != rhs->rover_state) {
    return false;
  }
  // heading
  if (lhs->heading != rhs->heading) {
    return false;
  }
  // voltage
  if (lhs->voltage != rhs->voltage) {
    return false;
  }
  // current
  if (lhs->current != rhs->current) {
    return false;
  }
  // state_of_charge
  if (lhs->state_of_charge != rhs->state_of_charge) {
    return false;
  }
  return true;
}

bool
kalman_interfaces__msg__ArcRscpResponse__copy(
  const kalman_interfaces__msg__ArcRscpResponse * input,
  kalman_interfaces__msg__ArcRscpResponse * output)
{
  if (!input || !output) {
    return false;
  }
  // type
  output->type = input->type;
  // latitude
  output->latitude = input->latitude;
  // longitude
  output->longitude = input->longitude;
  // altitude
  output->altitude = input->altitude;
  // distance
  output->distance = input->distance;
  // message
  if (!rosidl_runtime_c__String__copy(
      &(input->message), &(output->message)))
  {
    return false;
  }
  // rover_state
  output->rover_state = input->rover_state;
  // heading
  output->heading = input->heading;
  // voltage
  output->voltage = input->voltage;
  // current
  output->current = input->current;
  // state_of_charge
  output->state_of_charge = input->state_of_charge;
  return true;
}

kalman_interfaces__msg__ArcRscpResponse *
kalman_interfaces__msg__ArcRscpResponse__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArcRscpResponse * msg = (kalman_interfaces__msg__ArcRscpResponse *)allocator.allocate(sizeof(kalman_interfaces__msg__ArcRscpResponse), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__msg__ArcRscpResponse));
  bool success = kalman_interfaces__msg__ArcRscpResponse__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__msg__ArcRscpResponse__destroy(kalman_interfaces__msg__ArcRscpResponse * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__msg__ArcRscpResponse__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__msg__ArcRscpResponse__Sequence__init(kalman_interfaces__msg__ArcRscpResponse__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArcRscpResponse * data = NULL;

  if (size) {
    data = (kalman_interfaces__msg__ArcRscpResponse *)allocator.zero_allocate(size, sizeof(kalman_interfaces__msg__ArcRscpResponse), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__msg__ArcRscpResponse__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__msg__ArcRscpResponse__fini(&data[i - 1]);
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
kalman_interfaces__msg__ArcRscpResponse__Sequence__fini(kalman_interfaces__msg__ArcRscpResponse__Sequence * array)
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
      kalman_interfaces__msg__ArcRscpResponse__fini(&array->data[i]);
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

kalman_interfaces__msg__ArcRscpResponse__Sequence *
kalman_interfaces__msg__ArcRscpResponse__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArcRscpResponse__Sequence * array = (kalman_interfaces__msg__ArcRscpResponse__Sequence *)allocator.allocate(sizeof(kalman_interfaces__msg__ArcRscpResponse__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__msg__ArcRscpResponse__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__msg__ArcRscpResponse__Sequence__destroy(kalman_interfaces__msg__ArcRscpResponse__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__msg__ArcRscpResponse__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__msg__ArcRscpResponse__Sequence__are_equal(const kalman_interfaces__msg__ArcRscpResponse__Sequence * lhs, const kalman_interfaces__msg__ArcRscpResponse__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__msg__ArcRscpResponse__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__msg__ArcRscpResponse__Sequence__copy(
  const kalman_interfaces__msg__ArcRscpResponse__Sequence * input,
  kalman_interfaces__msg__ArcRscpResponse__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__msg__ArcRscpResponse);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__msg__ArcRscpResponse * data =
      (kalman_interfaces__msg__ArcRscpResponse *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__msg__ArcRscpResponse__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__msg__ArcRscpResponse__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__msg__ArcRscpResponse__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}

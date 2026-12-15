// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/drill_telemetry__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
kalman_interfaces__msg__DrillTelemetry__init(kalman_interfaces__msg__DrillTelemetry * msg)
{
  if (!msg) {
    return false;
  }
  // depth_mm
  // rack_current
  // drill_current
  // flags
  // upper_limit_pressed
  // lower_limit_pressed
  // autonomy_active
  // based
  // autonomy_state
  return true;
}

void
kalman_interfaces__msg__DrillTelemetry__fini(kalman_interfaces__msg__DrillTelemetry * msg)
{
  if (!msg) {
    return;
  }
  // depth_mm
  // rack_current
  // drill_current
  // flags
  // upper_limit_pressed
  // lower_limit_pressed
  // autonomy_active
  // based
  // autonomy_state
}

bool
kalman_interfaces__msg__DrillTelemetry__are_equal(const kalman_interfaces__msg__DrillTelemetry * lhs, const kalman_interfaces__msg__DrillTelemetry * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // depth_mm
  if (lhs->depth_mm != rhs->depth_mm) {
    return false;
  }
  // rack_current
  if (lhs->rack_current != rhs->rack_current) {
    return false;
  }
  // drill_current
  if (lhs->drill_current != rhs->drill_current) {
    return false;
  }
  // flags
  if (lhs->flags != rhs->flags) {
    return false;
  }
  // upper_limit_pressed
  if (lhs->upper_limit_pressed != rhs->upper_limit_pressed) {
    return false;
  }
  // lower_limit_pressed
  if (lhs->lower_limit_pressed != rhs->lower_limit_pressed) {
    return false;
  }
  // autonomy_active
  if (lhs->autonomy_active != rhs->autonomy_active) {
    return false;
  }
  // based
  if (lhs->based != rhs->based) {
    return false;
  }
  // autonomy_state
  if (lhs->autonomy_state != rhs->autonomy_state) {
    return false;
  }
  return true;
}

bool
kalman_interfaces__msg__DrillTelemetry__copy(
  const kalman_interfaces__msg__DrillTelemetry * input,
  kalman_interfaces__msg__DrillTelemetry * output)
{
  if (!input || !output) {
    return false;
  }
  // depth_mm
  output->depth_mm = input->depth_mm;
  // rack_current
  output->rack_current = input->rack_current;
  // drill_current
  output->drill_current = input->drill_current;
  // flags
  output->flags = input->flags;
  // upper_limit_pressed
  output->upper_limit_pressed = input->upper_limit_pressed;
  // lower_limit_pressed
  output->lower_limit_pressed = input->lower_limit_pressed;
  // autonomy_active
  output->autonomy_active = input->autonomy_active;
  // based
  output->based = input->based;
  // autonomy_state
  output->autonomy_state = input->autonomy_state;
  return true;
}

kalman_interfaces__msg__DrillTelemetry *
kalman_interfaces__msg__DrillTelemetry__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__DrillTelemetry * msg = (kalman_interfaces__msg__DrillTelemetry *)allocator.allocate(sizeof(kalman_interfaces__msg__DrillTelemetry), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__msg__DrillTelemetry));
  bool success = kalman_interfaces__msg__DrillTelemetry__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__msg__DrillTelemetry__destroy(kalman_interfaces__msg__DrillTelemetry * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__msg__DrillTelemetry__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__msg__DrillTelemetry__Sequence__init(kalman_interfaces__msg__DrillTelemetry__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__DrillTelemetry * data = NULL;

  if (size) {
    data = (kalman_interfaces__msg__DrillTelemetry *)allocator.zero_allocate(size, sizeof(kalman_interfaces__msg__DrillTelemetry), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__msg__DrillTelemetry__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__msg__DrillTelemetry__fini(&data[i - 1]);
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
kalman_interfaces__msg__DrillTelemetry__Sequence__fini(kalman_interfaces__msg__DrillTelemetry__Sequence * array)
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
      kalman_interfaces__msg__DrillTelemetry__fini(&array->data[i]);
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

kalman_interfaces__msg__DrillTelemetry__Sequence *
kalman_interfaces__msg__DrillTelemetry__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__DrillTelemetry__Sequence * array = (kalman_interfaces__msg__DrillTelemetry__Sequence *)allocator.allocate(sizeof(kalman_interfaces__msg__DrillTelemetry__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__msg__DrillTelemetry__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__msg__DrillTelemetry__Sequence__destroy(kalman_interfaces__msg__DrillTelemetry__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__msg__DrillTelemetry__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__msg__DrillTelemetry__Sequence__are_equal(const kalman_interfaces__msg__DrillTelemetry__Sequence * lhs, const kalman_interfaces__msg__DrillTelemetry__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__msg__DrillTelemetry__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__msg__DrillTelemetry__Sequence__copy(
  const kalman_interfaces__msg__DrillTelemetry__Sequence * input,
  kalman_interfaces__msg__DrillTelemetry__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__msg__DrillTelemetry);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__msg__DrillTelemetry * data =
      (kalman_interfaces__msg__DrillTelemetry *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__msg__DrillTelemetry__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__msg__DrillTelemetry__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__msg__DrillTelemetry__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}

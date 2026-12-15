// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from kalman_interfaces:msg/ArmState.idl
// generated code does not contain a copyright notice
#include "kalman_interfaces/msg/detail/arm_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `servo_status`
#include "rosidl_runtime_c/string_functions.h"

bool
kalman_interfaces__msg__ArmState__init(kalman_interfaces__msg__ArmState * msg)
{
  if (!msg) {
    return false;
  }
  // servo_status
  if (!rosidl_runtime_c__String__init(&msg->servo_status)) {
    kalman_interfaces__msg__ArmState__fini(msg);
    return false;
  }
  // joint_1
  // joint_2
  // joint_3
  // joint_4
  // joint_5
  // joint_6
  // gripper_moving_joint
  // collision_velocity_factor
  return true;
}

void
kalman_interfaces__msg__ArmState__fini(kalman_interfaces__msg__ArmState * msg)
{
  if (!msg) {
    return;
  }
  // servo_status
  rosidl_runtime_c__String__fini(&msg->servo_status);
  // joint_1
  // joint_2
  // joint_3
  // joint_4
  // joint_5
  // joint_6
  // gripper_moving_joint
  // collision_velocity_factor
}

bool
kalman_interfaces__msg__ArmState__are_equal(const kalman_interfaces__msg__ArmState * lhs, const kalman_interfaces__msg__ArmState * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // servo_status
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->servo_status), &(rhs->servo_status)))
  {
    return false;
  }
  // joint_1
  if (lhs->joint_1 != rhs->joint_1) {
    return false;
  }
  // joint_2
  if (lhs->joint_2 != rhs->joint_2) {
    return false;
  }
  // joint_3
  if (lhs->joint_3 != rhs->joint_3) {
    return false;
  }
  // joint_4
  if (lhs->joint_4 != rhs->joint_4) {
    return false;
  }
  // joint_5
  if (lhs->joint_5 != rhs->joint_5) {
    return false;
  }
  // joint_6
  if (lhs->joint_6 != rhs->joint_6) {
    return false;
  }
  // gripper_moving_joint
  if (lhs->gripper_moving_joint != rhs->gripper_moving_joint) {
    return false;
  }
  // collision_velocity_factor
  if (lhs->collision_velocity_factor != rhs->collision_velocity_factor) {
    return false;
  }
  return true;
}

bool
kalman_interfaces__msg__ArmState__copy(
  const kalman_interfaces__msg__ArmState * input,
  kalman_interfaces__msg__ArmState * output)
{
  if (!input || !output) {
    return false;
  }
  // servo_status
  if (!rosidl_runtime_c__String__copy(
      &(input->servo_status), &(output->servo_status)))
  {
    return false;
  }
  // joint_1
  output->joint_1 = input->joint_1;
  // joint_2
  output->joint_2 = input->joint_2;
  // joint_3
  output->joint_3 = input->joint_3;
  // joint_4
  output->joint_4 = input->joint_4;
  // joint_5
  output->joint_5 = input->joint_5;
  // joint_6
  output->joint_6 = input->joint_6;
  // gripper_moving_joint
  output->gripper_moving_joint = input->gripper_moving_joint;
  // collision_velocity_factor
  output->collision_velocity_factor = input->collision_velocity_factor;
  return true;
}

kalman_interfaces__msg__ArmState *
kalman_interfaces__msg__ArmState__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArmState * msg = (kalman_interfaces__msg__ArmState *)allocator.allocate(sizeof(kalman_interfaces__msg__ArmState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(kalman_interfaces__msg__ArmState));
  bool success = kalman_interfaces__msg__ArmState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
kalman_interfaces__msg__ArmState__destroy(kalman_interfaces__msg__ArmState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    kalman_interfaces__msg__ArmState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
kalman_interfaces__msg__ArmState__Sequence__init(kalman_interfaces__msg__ArmState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArmState * data = NULL;

  if (size) {
    data = (kalman_interfaces__msg__ArmState *)allocator.zero_allocate(size, sizeof(kalman_interfaces__msg__ArmState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = kalman_interfaces__msg__ArmState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        kalman_interfaces__msg__ArmState__fini(&data[i - 1]);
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
kalman_interfaces__msg__ArmState__Sequence__fini(kalman_interfaces__msg__ArmState__Sequence * array)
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
      kalman_interfaces__msg__ArmState__fini(&array->data[i]);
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

kalman_interfaces__msg__ArmState__Sequence *
kalman_interfaces__msg__ArmState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  kalman_interfaces__msg__ArmState__Sequence * array = (kalman_interfaces__msg__ArmState__Sequence *)allocator.allocate(sizeof(kalman_interfaces__msg__ArmState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = kalman_interfaces__msg__ArmState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
kalman_interfaces__msg__ArmState__Sequence__destroy(kalman_interfaces__msg__ArmState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    kalman_interfaces__msg__ArmState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
kalman_interfaces__msg__ArmState__Sequence__are_equal(const kalman_interfaces__msg__ArmState__Sequence * lhs, const kalman_interfaces__msg__ArmState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!kalman_interfaces__msg__ArmState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
kalman_interfaces__msg__ArmState__Sequence__copy(
  const kalman_interfaces__msg__ArmState__Sequence * input,
  kalman_interfaces__msg__ArmState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(kalman_interfaces__msg__ArmState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    kalman_interfaces__msg__ArmState * data =
      (kalman_interfaces__msg__ArmState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!kalman_interfaces__msg__ArmState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          kalman_interfaces__msg__ArmState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!kalman_interfaces__msg__ArmState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}

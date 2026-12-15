// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from kalman_interfaces:msg/ArmFkCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "kalman_interfaces/msg/detail/arm_fk_command__struct.h"
#include "kalman_interfaces/msg/detail/arm_fk_command__functions.h"


ROSIDL_GENERATOR_C_EXPORT
bool kalman_interfaces__msg__arm_fk_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[51];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("kalman_interfaces.msg._arm_fk_command.ArmFkCommand", full_classname_dest, 50) == 0);
  }
  kalman_interfaces__msg__ArmFkCommand * ros_message = _ros_message;
  {  // gripper
    PyObject * field = PyObject_GetAttrString(_pymsg, "gripper");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gripper = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_1 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_2 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_3
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_3");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_3 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_4
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_4");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_4 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_5
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_5");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_5 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // joint_6
    PyObject * field = PyObject_GetAttrString(_pymsg, "joint_6");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->joint_6 = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * kalman_interfaces__msg__arm_fk_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of ArmFkCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("kalman_interfaces.msg._arm_fk_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "ArmFkCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  kalman_interfaces__msg__ArmFkCommand * ros_message = (kalman_interfaces__msg__ArmFkCommand *)raw_ros_message;
  {  // gripper
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gripper);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gripper", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_3
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_3);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_3", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_4
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_4);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_4", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_5
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_5);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_5", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // joint_6
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->joint_6);
    {
      int rc = PyObject_SetAttrString(_pymessage, "joint_6", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}

// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from kalman_interfaces:msg/DrillTelemetry.idl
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
#include "kalman_interfaces/msg/detail/drill_telemetry__struct.h"
#include "kalman_interfaces/msg/detail/drill_telemetry__functions.h"


ROSIDL_GENERATOR_C_EXPORT
bool kalman_interfaces__msg__drill_telemetry__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[54];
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
    assert(strncmp("kalman_interfaces.msg._drill_telemetry.DrillTelemetry", full_classname_dest, 53) == 0);
  }
  kalman_interfaces__msg__DrillTelemetry * ros_message = _ros_message;
  {  // depth_mm
    PyObject * field = PyObject_GetAttrString(_pymsg, "depth_mm");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->depth_mm = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // rack_current
    PyObject * field = PyObject_GetAttrString(_pymsg, "rack_current");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->rack_current = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // drill_current
    PyObject * field = PyObject_GetAttrString(_pymsg, "drill_current");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->drill_current = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // flags
    PyObject * field = PyObject_GetAttrString(_pymsg, "flags");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->flags = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // upper_limit_pressed
    PyObject * field = PyObject_GetAttrString(_pymsg, "upper_limit_pressed");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->upper_limit_pressed = (Py_True == field);
    Py_DECREF(field);
  }
  {  // lower_limit_pressed
    PyObject * field = PyObject_GetAttrString(_pymsg, "lower_limit_pressed");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->lower_limit_pressed = (Py_True == field);
    Py_DECREF(field);
  }
  {  // autonomy_active
    PyObject * field = PyObject_GetAttrString(_pymsg, "autonomy_active");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->autonomy_active = (Py_True == field);
    Py_DECREF(field);
  }
  {  // based
    PyObject * field = PyObject_GetAttrString(_pymsg, "based");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->based = (Py_True == field);
    Py_DECREF(field);
  }
  {  // autonomy_state
    PyObject * field = PyObject_GetAttrString(_pymsg, "autonomy_state");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->autonomy_state = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * kalman_interfaces__msg__drill_telemetry__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of DrillTelemetry */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("kalman_interfaces.msg._drill_telemetry");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "DrillTelemetry");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  kalman_interfaces__msg__DrillTelemetry * ros_message = (kalman_interfaces__msg__DrillTelemetry *)raw_ros_message;
  {  // depth_mm
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->depth_mm);
    {
      int rc = PyObject_SetAttrString(_pymessage, "depth_mm", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rack_current
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->rack_current);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rack_current", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // drill_current
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->drill_current);
    {
      int rc = PyObject_SetAttrString(_pymessage, "drill_current", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // flags
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->flags);
    {
      int rc = PyObject_SetAttrString(_pymessage, "flags", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // upper_limit_pressed
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->upper_limit_pressed ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "upper_limit_pressed", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // lower_limit_pressed
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->lower_limit_pressed ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "lower_limit_pressed", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // autonomy_active
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->autonomy_active ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "autonomy_active", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // based
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->based ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "based", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // autonomy_state
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->autonomy_state);
    {
      int rc = PyObject_SetAttrString(_pymessage, "autonomy_state", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}

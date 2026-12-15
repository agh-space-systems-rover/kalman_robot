# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/WheelTemperature.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_WheelTemperature(type):
    """Metaclass of message 'WheelTemperature'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('kalman_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'kalman_interfaces.msg.WheelTemperature')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__wheel_temperature
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__wheel_temperature
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__wheel_temperature
            cls._TYPE_SUPPORT = module.type_support_msg__msg__wheel_temperature
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__wheel_temperature

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class WheelTemperature(metaclass=Metaclass_WheelTemperature):
    """Message class 'WheelTemperature'."""

    __slots__ = [
        '_motor',
        '_swivel',
    ]

    _fields_and_field_types = {
        'motor': 'float',
        'swivel': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.motor = kwargs.get('motor', float())
        self.swivel = kwargs.get('swivel', float())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.motor != other.motor:
            return False
        if self.swivel != other.swivel:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def motor(self):
        """Message field 'motor'."""
        return self._motor

    @motor.setter
    def motor(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'motor' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'motor' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._motor = value

    @builtins.property
    def swivel(self):
        """Message field 'swivel'."""
        return self._swivel

    @swivel.setter
    def swivel(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'swivel' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'swivel' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._swivel = value

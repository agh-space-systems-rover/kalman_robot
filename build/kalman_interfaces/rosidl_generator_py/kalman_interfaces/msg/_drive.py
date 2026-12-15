# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/Drive.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_Drive(type):
    """Metaclass of message 'Drive'."""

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
                'kalman_interfaces.msg.Drive')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__drive
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__drive
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__drive
            cls._TYPE_SUPPORT = module.type_support_msg__msg__drive
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__drive

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class Drive(metaclass=Metaclass_Drive):
    """Message class 'Drive'."""

    __slots__ = [
        '_speed',
        '_inv_radius',
        '_sin_angle',
        '_rotation',
    ]

    _fields_and_field_types = {
        'speed': 'float',
        'inv_radius': 'float',
        'sin_angle': 'float',
        'rotation': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.speed = kwargs.get('speed', float())
        self.inv_radius = kwargs.get('inv_radius', float())
        self.sin_angle = kwargs.get('sin_angle', float())
        self.rotation = kwargs.get('rotation', float())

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
        if self.speed != other.speed:
            return False
        if self.inv_radius != other.inv_radius:
            return False
        if self.sin_angle != other.sin_angle:
            return False
        if self.rotation != other.rotation:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def speed(self):
        """Message field 'speed'."""
        return self._speed

    @speed.setter
    def speed(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'speed' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'speed' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._speed = value

    @builtins.property
    def inv_radius(self):
        """Message field 'inv_radius'."""
        return self._inv_radius

    @inv_radius.setter
    def inv_radius(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'inv_radius' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'inv_radius' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._inv_radius = value

    @builtins.property
    def sin_angle(self):
        """Message field 'sin_angle'."""
        return self._sin_angle

    @sin_angle.setter
    def sin_angle(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'sin_angle' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'sin_angle' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._sin_angle = value

    @builtins.property
    def rotation(self):
        """Message field 'rotation'."""
        return self._rotation

    @rotation.setter
    def rotation(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'rotation' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'rotation' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._rotation = value

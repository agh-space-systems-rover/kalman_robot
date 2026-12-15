# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/DrillTelemetry.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_DrillTelemetry(type):
    """Metaclass of message 'DrillTelemetry'."""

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
                'kalman_interfaces.msg.DrillTelemetry')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__drill_telemetry
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__drill_telemetry
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__drill_telemetry
            cls._TYPE_SUPPORT = module.type_support_msg__msg__drill_telemetry
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__drill_telemetry

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class DrillTelemetry(metaclass=Metaclass_DrillTelemetry):
    """Message class 'DrillTelemetry'."""

    __slots__ = [
        '_depth_mm',
        '_rack_current',
        '_drill_current',
        '_flags',
        '_upper_limit_pressed',
        '_lower_limit_pressed',
        '_autonomy_active',
        '_based',
        '_autonomy_state',
    ]

    _fields_and_field_types = {
        'depth_mm': 'float',
        'rack_current': 'float',
        'drill_current': 'float',
        'flags': 'uint8',
        'upper_limit_pressed': 'boolean',
        'lower_limit_pressed': 'boolean',
        'autonomy_active': 'boolean',
        'based': 'boolean',
        'autonomy_state': 'uint8',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.depth_mm = kwargs.get('depth_mm', float())
        self.rack_current = kwargs.get('rack_current', float())
        self.drill_current = kwargs.get('drill_current', float())
        self.flags = kwargs.get('flags', int())
        self.upper_limit_pressed = kwargs.get('upper_limit_pressed', bool())
        self.lower_limit_pressed = kwargs.get('lower_limit_pressed', bool())
        self.autonomy_active = kwargs.get('autonomy_active', bool())
        self.based = kwargs.get('based', bool())
        self.autonomy_state = kwargs.get('autonomy_state', int())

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
        if self.depth_mm != other.depth_mm:
            return False
        if self.rack_current != other.rack_current:
            return False
        if self.drill_current != other.drill_current:
            return False
        if self.flags != other.flags:
            return False
        if self.upper_limit_pressed != other.upper_limit_pressed:
            return False
        if self.lower_limit_pressed != other.lower_limit_pressed:
            return False
        if self.autonomy_active != other.autonomy_active:
            return False
        if self.based != other.based:
            return False
        if self.autonomy_state != other.autonomy_state:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def depth_mm(self):
        """Message field 'depth_mm'."""
        return self._depth_mm

    @depth_mm.setter
    def depth_mm(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'depth_mm' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'depth_mm' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._depth_mm = value

    @builtins.property
    def rack_current(self):
        """Message field 'rack_current'."""
        return self._rack_current

    @rack_current.setter
    def rack_current(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'rack_current' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'rack_current' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._rack_current = value

    @builtins.property
    def drill_current(self):
        """Message field 'drill_current'."""
        return self._drill_current

    @drill_current.setter
    def drill_current(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'drill_current' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'drill_current' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._drill_current = value

    @builtins.property
    def flags(self):
        """Message field 'flags'."""
        return self._flags

    @flags.setter
    def flags(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'flags' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'flags' field must be an unsigned integer in [0, 255]"
        self._flags = value

    @builtins.property
    def upper_limit_pressed(self):
        """Message field 'upper_limit_pressed'."""
        return self._upper_limit_pressed

    @upper_limit_pressed.setter
    def upper_limit_pressed(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'upper_limit_pressed' field must be of type 'bool'"
        self._upper_limit_pressed = value

    @builtins.property
    def lower_limit_pressed(self):
        """Message field 'lower_limit_pressed'."""
        return self._lower_limit_pressed

    @lower_limit_pressed.setter
    def lower_limit_pressed(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'lower_limit_pressed' field must be of type 'bool'"
        self._lower_limit_pressed = value

    @builtins.property
    def autonomy_active(self):
        """Message field 'autonomy_active'."""
        return self._autonomy_active

    @autonomy_active.setter
    def autonomy_active(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'autonomy_active' field must be of type 'bool'"
        self._autonomy_active = value

    @builtins.property
    def based(self):
        """Message field 'based'."""
        return self._based

    @based.setter
    def based(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'based' field must be of type 'bool'"
        self._based = value

    @builtins.property
    def autonomy_state(self):
        """Message field 'autonomy_state'."""
        return self._autonomy_state

    @autonomy_state.setter
    def autonomy_state(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'autonomy_state' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'autonomy_state' field must be an unsigned integer in [0, 255]"
        self._autonomy_state = value

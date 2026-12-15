# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/ArcRscpRequest.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArcRscpRequest(type):
    """Metaclass of message 'ArcRscpRequest'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'ARM_DISARM': 0,
        'SET_STAGE': 1,
        'NAV_TO_GPS': 2,
        'SEARCH_AREA': 3,
        'START_EXPLORATION': 4,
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
                'kalman_interfaces.msg.ArcRscpRequest')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arc_rscp_request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arc_rscp_request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arc_rscp_request
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arc_rscp_request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arc_rscp_request

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'ARM_DISARM': cls.__constants['ARM_DISARM'],
            'SET_STAGE': cls.__constants['SET_STAGE'],
            'NAV_TO_GPS': cls.__constants['NAV_TO_GPS'],
            'SEARCH_AREA': cls.__constants['SEARCH_AREA'],
            'START_EXPLORATION': cls.__constants['START_EXPLORATION'],
        }

    @property
    def ARM_DISARM(self):
        """Message constant 'ARM_DISARM'."""
        return Metaclass_ArcRscpRequest.__constants['ARM_DISARM']

    @property
    def SET_STAGE(self):
        """Message constant 'SET_STAGE'."""
        return Metaclass_ArcRscpRequest.__constants['SET_STAGE']

    @property
    def NAV_TO_GPS(self):
        """Message constant 'NAV_TO_GPS'."""
        return Metaclass_ArcRscpRequest.__constants['NAV_TO_GPS']

    @property
    def SEARCH_AREA(self):
        """Message constant 'SEARCH_AREA'."""
        return Metaclass_ArcRscpRequest.__constants['SEARCH_AREA']

    @property
    def START_EXPLORATION(self):
        """Message constant 'START_EXPLORATION'."""
        return Metaclass_ArcRscpRequest.__constants['START_EXPLORATION']


class ArcRscpRequest(metaclass=Metaclass_ArcRscpRequest):
    """
    Message class 'ArcRscpRequest'.

    Constants:
      ARM_DISARM
      SET_STAGE
      NAV_TO_GPS
      SEARCH_AREA
      START_EXPLORATION
    """

    __slots__ = [
        '_type',
        '_arm',
        '_stage',
        '_latitude',
        '_longitude',
        '_radius',
    ]

    _fields_and_field_types = {
        'type': 'int32',
        'arm': 'boolean',
        'stage': 'uint32',
        'latitude': 'double',
        'longitude': 'double',
        'radius': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.type = kwargs.get('type', int())
        self.arm = kwargs.get('arm', bool())
        self.stage = kwargs.get('stage', int())
        self.latitude = kwargs.get('latitude', float())
        self.longitude = kwargs.get('longitude', float())
        self.radius = kwargs.get('radius', float())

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
        if self.type != other.type:
            return False
        if self.arm != other.arm:
            return False
        if self.stage != other.stage:
            return False
        if self.latitude != other.latitude:
            return False
        if self.longitude != other.longitude:
            return False
        if self.radius != other.radius:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property  # noqa: A003
    def type(self):  # noqa: A003
        """Message field 'type'."""
        return self._type

    @type.setter  # noqa: A003
    def type(self, value):  # noqa: A003
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'type' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'type' field must be an integer in [-2147483648, 2147483647]"
        self._type = value

    @builtins.property
    def arm(self):
        """Message field 'arm'."""
        return self._arm

    @arm.setter
    def arm(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'arm' field must be of type 'bool'"
        self._arm = value

    @builtins.property
    def stage(self):
        """Message field 'stage'."""
        return self._stage

    @stage.setter
    def stage(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'stage' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'stage' field must be an unsigned integer in [0, 4294967295]"
        self._stage = value

    @builtins.property
    def latitude(self):
        """Message field 'latitude'."""
        return self._latitude

    @latitude.setter
    def latitude(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'latitude' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'latitude' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._latitude = value

    @builtins.property
    def longitude(self):
        """Message field 'longitude'."""
        return self._longitude

    @longitude.setter
    def longitude(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'longitude' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'longitude' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._longitude = value

    @builtins.property
    def radius(self):
        """Message field 'radius'."""
        return self._radius

    @radius.setter
    def radius(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'radius' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'radius' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._radius = value

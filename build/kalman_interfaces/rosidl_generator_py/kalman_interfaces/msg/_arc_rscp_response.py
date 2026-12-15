# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/ArcRscpResponse.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArcRscpResponse(type):
    """Metaclass of message 'ArcRscpResponse'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'ACK': 0,
        'TASK_FINISHED': 1,
        'GPS_COORDINATE': 2,
        'DISTANCE': 3,
        'MESSAGE': 4,
        'ROVER_STATUS': 5,
        'ROVER_STATE_DISARMED': 0,
        'ROVER_STATE_AUTONOMOUS': 1,
        'ROVER_STATE_MANUAL': 2,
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
                'kalman_interfaces.msg.ArcRscpResponse')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arc_rscp_response
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arc_rscp_response
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arc_rscp_response
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arc_rscp_response
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arc_rscp_response

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'ACK': cls.__constants['ACK'],
            'TASK_FINISHED': cls.__constants['TASK_FINISHED'],
            'GPS_COORDINATE': cls.__constants['GPS_COORDINATE'],
            'DISTANCE': cls.__constants['DISTANCE'],
            'MESSAGE': cls.__constants['MESSAGE'],
            'ROVER_STATUS': cls.__constants['ROVER_STATUS'],
            'ROVER_STATE_DISARMED': cls.__constants['ROVER_STATE_DISARMED'],
            'ROVER_STATE_AUTONOMOUS': cls.__constants['ROVER_STATE_AUTONOMOUS'],
            'ROVER_STATE_MANUAL': cls.__constants['ROVER_STATE_MANUAL'],
        }

    @property
    def ACK(self):
        """Message constant 'ACK'."""
        return Metaclass_ArcRscpResponse.__constants['ACK']

    @property
    def TASK_FINISHED(self):
        """Message constant 'TASK_FINISHED'."""
        return Metaclass_ArcRscpResponse.__constants['TASK_FINISHED']

    @property
    def GPS_COORDINATE(self):
        """Message constant 'GPS_COORDINATE'."""
        return Metaclass_ArcRscpResponse.__constants['GPS_COORDINATE']

    @property
    def DISTANCE(self):
        """Message constant 'DISTANCE'."""
        return Metaclass_ArcRscpResponse.__constants['DISTANCE']

    @property
    def MESSAGE(self):
        """Message constant 'MESSAGE'."""
        return Metaclass_ArcRscpResponse.__constants['MESSAGE']

    @property
    def ROVER_STATUS(self):
        """Message constant 'ROVER_STATUS'."""
        return Metaclass_ArcRscpResponse.__constants['ROVER_STATUS']

    @property
    def ROVER_STATE_DISARMED(self):
        """Message constant 'ROVER_STATE_DISARMED'."""
        return Metaclass_ArcRscpResponse.__constants['ROVER_STATE_DISARMED']

    @property
    def ROVER_STATE_AUTONOMOUS(self):
        """Message constant 'ROVER_STATE_AUTONOMOUS'."""
        return Metaclass_ArcRscpResponse.__constants['ROVER_STATE_AUTONOMOUS']

    @property
    def ROVER_STATE_MANUAL(self):
        """Message constant 'ROVER_STATE_MANUAL'."""
        return Metaclass_ArcRscpResponse.__constants['ROVER_STATE_MANUAL']


class ArcRscpResponse(metaclass=Metaclass_ArcRscpResponse):
    """
    Message class 'ArcRscpResponse'.

    Constants:
      ACK
      TASK_FINISHED
      GPS_COORDINATE
      DISTANCE
      MESSAGE
      ROVER_STATUS
      ROVER_STATE_DISARMED
      ROVER_STATE_AUTONOMOUS
      ROVER_STATE_MANUAL
    """

    __slots__ = [
        '_type',
        '_latitude',
        '_longitude',
        '_altitude',
        '_distance',
        '_message',
        '_rover_state',
        '_heading',
        '_voltage',
        '_current',
        '_state_of_charge',
    ]

    _fields_and_field_types = {
        'type': 'int32',
        'latitude': 'double',
        'longitude': 'double',
        'altitude': 'float',
        'distance': 'double',
        'message': 'string',
        'rover_state': 'int32',
        'heading': 'double',
        'voltage': 'float',
        'current': 'float',
        'state_of_charge': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.type = kwargs.get('type', int())
        self.latitude = kwargs.get('latitude', float())
        self.longitude = kwargs.get('longitude', float())
        self.altitude = kwargs.get('altitude', float())
        self.distance = kwargs.get('distance', float())
        self.message = kwargs.get('message', str())
        self.rover_state = kwargs.get('rover_state', int())
        self.heading = kwargs.get('heading', float())
        self.voltage = kwargs.get('voltage', float())
        self.current = kwargs.get('current', float())
        self.state_of_charge = kwargs.get('state_of_charge', float())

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
        if self.latitude != other.latitude:
            return False
        if self.longitude != other.longitude:
            return False
        if self.altitude != other.altitude:
            return False
        if self.distance != other.distance:
            return False
        if self.message != other.message:
            return False
        if self.rover_state != other.rover_state:
            return False
        if self.heading != other.heading:
            return False
        if self.voltage != other.voltage:
            return False
        if self.current != other.current:
            return False
        if self.state_of_charge != other.state_of_charge:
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
    def altitude(self):
        """Message field 'altitude'."""
        return self._altitude

    @altitude.setter
    def altitude(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'altitude' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'altitude' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._altitude = value

    @builtins.property
    def distance(self):
        """Message field 'distance'."""
        return self._distance

    @distance.setter
    def distance(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'distance' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'distance' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._distance = value

    @builtins.property
    def message(self):
        """Message field 'message'."""
        return self._message

    @message.setter
    def message(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'message' field must be of type 'str'"
        self._message = value

    @builtins.property
    def rover_state(self):
        """Message field 'rover_state'."""
        return self._rover_state

    @rover_state.setter
    def rover_state(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'rover_state' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'rover_state' field must be an integer in [-2147483648, 2147483647]"
        self._rover_state = value

    @builtins.property
    def heading(self):
        """Message field 'heading'."""
        return self._heading

    @heading.setter
    def heading(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'heading' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'heading' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._heading = value

    @builtins.property
    def voltage(self):
        """Message field 'voltage'."""
        return self._voltage

    @voltage.setter
    def voltage(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'voltage' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'voltage' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._voltage = value

    @builtins.property
    def current(self):
        """Message field 'current'."""
        return self._current

    @current.setter
    def current(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'current' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'current' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._current = value

    @builtins.property
    def state_of_charge(self):
        """Message field 'state_of_charge'."""
        return self._state_of_charge

    @state_of_charge.setter
    def state_of_charge(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'state_of_charge' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'state_of_charge' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._state_of_charge = value

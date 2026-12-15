# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:action/SupervisorGpsArUcoSearch.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_SupervisorGpsArUcoSearch_Goal(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_Goal'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_Goal')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__goal
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__goal
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__goal
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__goal
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__goal

            from geographic_msgs.msg import GeoPoint
            if GeoPoint.__class__._TYPE_SUPPORT is None:
                GeoPoint.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_Goal(metaclass=Metaclass_SupervisorGpsArUcoSearch_Goal):
    """Message class 'SupervisorGpsArUcoSearch_Goal'."""

    __slots__ = [
        '_initial_location',
        '_marker_id',
    ]

    _fields_and_field_types = {
        'initial_location': 'geographic_msgs/GeoPoint',
        'marker_id': 'uint16',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['geographic_msgs', 'msg'], 'GeoPoint'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from geographic_msgs.msg import GeoPoint
        self.initial_location = kwargs.get('initial_location', GeoPoint())
        self.marker_id = kwargs.get('marker_id', int())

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
        if self.initial_location != other.initial_location:
            return False
        if self.marker_id != other.marker_id:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def initial_location(self):
        """Message field 'initial_location'."""
        return self._initial_location

    @initial_location.setter
    def initial_location(self, value):
        if __debug__:
            from geographic_msgs.msg import GeoPoint
            assert \
                isinstance(value, GeoPoint), \
                "The 'initial_location' field must be a sub message of type 'GeoPoint'"
        self._initial_location = value

    @builtins.property
    def marker_id(self):
        """Message field 'marker_id'."""
        return self._marker_id

    @marker_id.setter
    def marker_id(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'marker_id' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'marker_id' field must be an unsigned integer in [0, 65535]"
        self._marker_id = value


# Import statements for member types

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_Result(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_Result'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_Result')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__result
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__result
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__result
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__result
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__result

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_Result(metaclass=Metaclass_SupervisorGpsArUcoSearch_Result):
    """Message class 'SupervisorGpsArUcoSearch_Result'."""

    __slots__ = [
    ]

    _fields_and_field_types = {
    }

    SLOT_TYPES = (
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))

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
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_Feedback(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_Feedback'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_Feedback')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__feedback
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__feedback
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__feedback
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__feedback
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__feedback

            from geographic_msgs.msg import GeoPoint
            if GeoPoint.__class__._TYPE_SUPPORT is None:
                GeoPoint.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_Feedback(metaclass=Metaclass_SupervisorGpsArUcoSearch_Feedback):
    """Message class 'SupervisorGpsArUcoSearch_Feedback'."""

    __slots__ = [
        '_state',
        '_marker_found',
        '_marker_location',
    ]

    _fields_and_field_types = {
        'state': 'string',
        'marker_found': 'boolean',
        'marker_location': 'geographic_msgs/GeoPoint',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geographic_msgs', 'msg'], 'GeoPoint'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.state = kwargs.get('state', str())
        self.marker_found = kwargs.get('marker_found', bool())
        from geographic_msgs.msg import GeoPoint
        self.marker_location = kwargs.get('marker_location', GeoPoint())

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
        if self.state != other.state:
            return False
        if self.marker_found != other.marker_found:
            return False
        if self.marker_location != other.marker_location:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def state(self):
        """Message field 'state'."""
        return self._state

    @state.setter
    def state(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'state' field must be of type 'str'"
        self._state = value

    @builtins.property
    def marker_found(self):
        """Message field 'marker_found'."""
        return self._marker_found

    @marker_found.setter
    def marker_found(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'marker_found' field must be of type 'bool'"
        self._marker_found = value

    @builtins.property
    def marker_location(self):
        """Message field 'marker_location'."""
        return self._marker_location

    @marker_location.setter
    def marker_location(self, value):
        if __debug__:
            from geographic_msgs.msg import GeoPoint
            assert \
                isinstance(value, GeoPoint), \
                "The 'marker_location' field must be a sub message of type 'GeoPoint'"
        self._marker_location = value


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_SendGoal_Request(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_SendGoal_Request'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_SendGoal_Request')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__send_goal__request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__send_goal__request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__send_goal__request
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__send_goal__request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__send_goal__request

            from kalman_interfaces.action import SupervisorGpsArUcoSearch
            if SupervisorGpsArUcoSearch.Goal.__class__._TYPE_SUPPORT is None:
                SupervisorGpsArUcoSearch.Goal.__class__.__import_type_support__()

            from unique_identifier_msgs.msg import UUID
            if UUID.__class__._TYPE_SUPPORT is None:
                UUID.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_SendGoal_Request(metaclass=Metaclass_SupervisorGpsArUcoSearch_SendGoal_Request):
    """Message class 'SupervisorGpsArUcoSearch_SendGoal_Request'."""

    __slots__ = [
        '_goal_id',
        '_goal',
    ]

    _fields_and_field_types = {
        'goal_id': 'unique_identifier_msgs/UUID',
        'goal': 'kalman_interfaces/SupervisorGpsArUcoSearch_Goal',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['unique_identifier_msgs', 'msg'], 'UUID'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['kalman_interfaces', 'action'], 'SupervisorGpsArUcoSearch_Goal'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from unique_identifier_msgs.msg import UUID
        self.goal_id = kwargs.get('goal_id', UUID())
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Goal
        self.goal = kwargs.get('goal', SupervisorGpsArUcoSearch_Goal())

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
        if self.goal_id != other.goal_id:
            return False
        if self.goal != other.goal:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def goal_id(self):
        """Message field 'goal_id'."""
        return self._goal_id

    @goal_id.setter
    def goal_id(self, value):
        if __debug__:
            from unique_identifier_msgs.msg import UUID
            assert \
                isinstance(value, UUID), \
                "The 'goal_id' field must be a sub message of type 'UUID'"
        self._goal_id = value

    @builtins.property
    def goal(self):
        """Message field 'goal'."""
        return self._goal

    @goal.setter
    def goal(self, value):
        if __debug__:
            from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Goal
            assert \
                isinstance(value, SupervisorGpsArUcoSearch_Goal), \
                "The 'goal' field must be a sub message of type 'SupervisorGpsArUcoSearch_Goal'"
        self._goal = value


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_SendGoal_Response(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_SendGoal_Response'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_SendGoal_Response')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__send_goal__response
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__send_goal__response
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__send_goal__response
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__send_goal__response
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__send_goal__response

            from builtin_interfaces.msg import Time
            if Time.__class__._TYPE_SUPPORT is None:
                Time.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_SendGoal_Response(metaclass=Metaclass_SupervisorGpsArUcoSearch_SendGoal_Response):
    """Message class 'SupervisorGpsArUcoSearch_SendGoal_Response'."""

    __slots__ = [
        '_accepted',
        '_stamp',
    ]

    _fields_and_field_types = {
        'accepted': 'boolean',
        'stamp': 'builtin_interfaces/Time',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['builtin_interfaces', 'msg'], 'Time'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.accepted = kwargs.get('accepted', bool())
        from builtin_interfaces.msg import Time
        self.stamp = kwargs.get('stamp', Time())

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
        if self.accepted != other.accepted:
            return False
        if self.stamp != other.stamp:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def accepted(self):
        """Message field 'accepted'."""
        return self._accepted

    @accepted.setter
    def accepted(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'accepted' field must be of type 'bool'"
        self._accepted = value

    @builtins.property
    def stamp(self):
        """Message field 'stamp'."""
        return self._stamp

    @stamp.setter
    def stamp(self, value):
        if __debug__:
            from builtin_interfaces.msg import Time
            assert \
                isinstance(value, Time), \
                "The 'stamp' field must be a sub message of type 'Time'"
        self._stamp = value


class Metaclass_SupervisorGpsArUcoSearch_SendGoal(type):
    """Metaclass of service 'SupervisorGpsArUcoSearch_SendGoal'."""

    _TYPE_SUPPORT = None

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('kalman_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_SendGoal')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._TYPE_SUPPORT = module.type_support_srv__action__supervisor_gps_ar_uco_search__send_goal

            from kalman_interfaces.action import _supervisor_gps_ar_uco_search
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal_Request._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal_Request.__import_type_support__()
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal_Response._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal_Response.__import_type_support__()


class SupervisorGpsArUcoSearch_SendGoal(metaclass=Metaclass_SupervisorGpsArUcoSearch_SendGoal):
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_SendGoal_Request as Request
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_SendGoal_Response as Response

    def __init__(self):
        raise NotImplementedError('Service classes can not be instantiated')


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_GetResult_Request(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_GetResult_Request'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_GetResult_Request')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__get_result__request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__get_result__request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__get_result__request
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__get_result__request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__get_result__request

            from unique_identifier_msgs.msg import UUID
            if UUID.__class__._TYPE_SUPPORT is None:
                UUID.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_GetResult_Request(metaclass=Metaclass_SupervisorGpsArUcoSearch_GetResult_Request):
    """Message class 'SupervisorGpsArUcoSearch_GetResult_Request'."""

    __slots__ = [
        '_goal_id',
    ]

    _fields_and_field_types = {
        'goal_id': 'unique_identifier_msgs/UUID',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['unique_identifier_msgs', 'msg'], 'UUID'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from unique_identifier_msgs.msg import UUID
        self.goal_id = kwargs.get('goal_id', UUID())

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
        if self.goal_id != other.goal_id:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def goal_id(self):
        """Message field 'goal_id'."""
        return self._goal_id

    @goal_id.setter
    def goal_id(self, value):
        if __debug__:
            from unique_identifier_msgs.msg import UUID
            assert \
                isinstance(value, UUID), \
                "The 'goal_id' field must be a sub message of type 'UUID'"
        self._goal_id = value


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_GetResult_Response(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_GetResult_Response'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_GetResult_Response')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__get_result__response
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__get_result__response
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__get_result__response
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__get_result__response
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__get_result__response

            from kalman_interfaces.action import SupervisorGpsArUcoSearch
            if SupervisorGpsArUcoSearch.Result.__class__._TYPE_SUPPORT is None:
                SupervisorGpsArUcoSearch.Result.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_GetResult_Response(metaclass=Metaclass_SupervisorGpsArUcoSearch_GetResult_Response):
    """Message class 'SupervisorGpsArUcoSearch_GetResult_Response'."""

    __slots__ = [
        '_status',
        '_result',
    ]

    _fields_and_field_types = {
        'status': 'int8',
        'result': 'kalman_interfaces/SupervisorGpsArUcoSearch_Result',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('int8'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['kalman_interfaces', 'action'], 'SupervisorGpsArUcoSearch_Result'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.status = kwargs.get('status', int())
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Result
        self.result = kwargs.get('result', SupervisorGpsArUcoSearch_Result())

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
        if self.status != other.status:
            return False
        if self.result != other.result:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def status(self):
        """Message field 'status'."""
        return self._status

    @status.setter
    def status(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'status' field must be of type 'int'"
            assert value >= -128 and value < 128, \
                "The 'status' field must be an integer in [-128, 127]"
        self._status = value

    @builtins.property
    def result(self):
        """Message field 'result'."""
        return self._result

    @result.setter
    def result(self, value):
        if __debug__:
            from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Result
            assert \
                isinstance(value, SupervisorGpsArUcoSearch_Result), \
                "The 'result' field must be a sub message of type 'SupervisorGpsArUcoSearch_Result'"
        self._result = value


class Metaclass_SupervisorGpsArUcoSearch_GetResult(type):
    """Metaclass of service 'SupervisorGpsArUcoSearch_GetResult'."""

    _TYPE_SUPPORT = None

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('kalman_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_GetResult')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._TYPE_SUPPORT = module.type_support_srv__action__supervisor_gps_ar_uco_search__get_result

            from kalman_interfaces.action import _supervisor_gps_ar_uco_search
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult_Request._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult_Request.__import_type_support__()
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult_Response._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult_Response.__import_type_support__()


class SupervisorGpsArUcoSearch_GetResult(metaclass=Metaclass_SupervisorGpsArUcoSearch_GetResult):
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_GetResult_Request as Request
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_GetResult_Response as Response

    def __init__(self):
        raise NotImplementedError('Service classes can not be instantiated')


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_SupervisorGpsArUcoSearch_FeedbackMessage(type):
    """Metaclass of message 'SupervisorGpsArUcoSearch_FeedbackMessage'."""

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
                'kalman_interfaces.action.SupervisorGpsArUcoSearch_FeedbackMessage')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__action__supervisor_gps_ar_uco_search__feedback_message
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__action__supervisor_gps_ar_uco_search__feedback_message
            cls._CONVERT_TO_PY = module.convert_to_py_msg__action__supervisor_gps_ar_uco_search__feedback_message
            cls._TYPE_SUPPORT = module.type_support_msg__action__supervisor_gps_ar_uco_search__feedback_message
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__action__supervisor_gps_ar_uco_search__feedback_message

            from kalman_interfaces.action import SupervisorGpsArUcoSearch
            if SupervisorGpsArUcoSearch.Feedback.__class__._TYPE_SUPPORT is None:
                SupervisorGpsArUcoSearch.Feedback.__class__.__import_type_support__()

            from unique_identifier_msgs.msg import UUID
            if UUID.__class__._TYPE_SUPPORT is None:
                UUID.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class SupervisorGpsArUcoSearch_FeedbackMessage(metaclass=Metaclass_SupervisorGpsArUcoSearch_FeedbackMessage):
    """Message class 'SupervisorGpsArUcoSearch_FeedbackMessage'."""

    __slots__ = [
        '_goal_id',
        '_feedback',
    ]

    _fields_and_field_types = {
        'goal_id': 'unique_identifier_msgs/UUID',
        'feedback': 'kalman_interfaces/SupervisorGpsArUcoSearch_Feedback',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['unique_identifier_msgs', 'msg'], 'UUID'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['kalman_interfaces', 'action'], 'SupervisorGpsArUcoSearch_Feedback'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from unique_identifier_msgs.msg import UUID
        self.goal_id = kwargs.get('goal_id', UUID())
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Feedback
        self.feedback = kwargs.get('feedback', SupervisorGpsArUcoSearch_Feedback())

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
        if self.goal_id != other.goal_id:
            return False
        if self.feedback != other.feedback:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def goal_id(self):
        """Message field 'goal_id'."""
        return self._goal_id

    @goal_id.setter
    def goal_id(self, value):
        if __debug__:
            from unique_identifier_msgs.msg import UUID
            assert \
                isinstance(value, UUID), \
                "The 'goal_id' field must be a sub message of type 'UUID'"
        self._goal_id = value

    @builtins.property
    def feedback(self):
        """Message field 'feedback'."""
        return self._feedback

    @feedback.setter
    def feedback(self, value):
        if __debug__:
            from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Feedback
            assert \
                isinstance(value, SupervisorGpsArUcoSearch_Feedback), \
                "The 'feedback' field must be a sub message of type 'SupervisorGpsArUcoSearch_Feedback'"
        self._feedback = value


class Metaclass_SupervisorGpsArUcoSearch(type):
    """Metaclass of action 'SupervisorGpsArUcoSearch'."""

    _TYPE_SUPPORT = None

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('kalman_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'kalman_interfaces.action.SupervisorGpsArUcoSearch')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._TYPE_SUPPORT = module.type_support_action__action__supervisor_gps_ar_uco_search

            from action_msgs.msg import _goal_status_array
            if _goal_status_array.Metaclass_GoalStatusArray._TYPE_SUPPORT is None:
                _goal_status_array.Metaclass_GoalStatusArray.__import_type_support__()
            from action_msgs.srv import _cancel_goal
            if _cancel_goal.Metaclass_CancelGoal._TYPE_SUPPORT is None:
                _cancel_goal.Metaclass_CancelGoal.__import_type_support__()

            from kalman_interfaces.action import _supervisor_gps_ar_uco_search
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_SendGoal.__import_type_support__()
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_GetResult.__import_type_support__()
            if _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_FeedbackMessage._TYPE_SUPPORT is None:
                _supervisor_gps_ar_uco_search.Metaclass_SupervisorGpsArUcoSearch_FeedbackMessage.__import_type_support__()


class SupervisorGpsArUcoSearch(metaclass=Metaclass_SupervisorGpsArUcoSearch):

    # The goal message defined in the action definition.
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Goal as Goal
    # The result message defined in the action definition.
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Result as Result
    # The feedback message defined in the action definition.
    from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_Feedback as Feedback

    class Impl:

        # The send_goal service using a wrapped version of the goal message as a request.
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_SendGoal as SendGoalService
        # The get_result service using a wrapped version of the result message as a response.
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_GetResult as GetResultService
        # The feedback message with generic fields which wraps the feedback message.
        from kalman_interfaces.action._supervisor_gps_ar_uco_search import SupervisorGpsArUcoSearch_FeedbackMessage as FeedbackMessage

        # The generic service to cancel a goal.
        from action_msgs.srv._cancel_goal import CancelGoal as CancelGoalService
        # The generic message for get the status of a goal.
        from action_msgs.msg._goal_status_array import GoalStatusArray as GoalStatusMessage

    def __init__(self):
        raise NotImplementedError('Action classes can not be instantiated')

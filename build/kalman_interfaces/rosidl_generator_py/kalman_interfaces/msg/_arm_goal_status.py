# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/ArmGoalStatus.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArmGoalStatus(type):
    """Metaclass of message 'ArmGoalStatus'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'SUCCESS': 0,
        'CANCELLING': 1,
        'CANCEL_SUCCESS': 2,
        'CANCEL_FAILED': 3,
        'ABORT_RECEIVED': 4,
        'GOAL_ACCEPTED': 5,
        'GOAL_REJECTED': 6,
        'FAILED': 7,
        'PREEMPTING': 8,
        'INVALID_ID': 9,
        'EXCEPTION': 11,
        'GOAL_SENDING': 12,
        'IDLE': 255,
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
                'kalman_interfaces.msg.ArmGoalStatus')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arm_goal_status
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arm_goal_status
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arm_goal_status
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arm_goal_status
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arm_goal_status

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'SUCCESS': cls.__constants['SUCCESS'],
            'CANCELLING': cls.__constants['CANCELLING'],
            'CANCEL_SUCCESS': cls.__constants['CANCEL_SUCCESS'],
            'CANCEL_FAILED': cls.__constants['CANCEL_FAILED'],
            'ABORT_RECEIVED': cls.__constants['ABORT_RECEIVED'],
            'GOAL_ACCEPTED': cls.__constants['GOAL_ACCEPTED'],
            'GOAL_REJECTED': cls.__constants['GOAL_REJECTED'],
            'FAILED': cls.__constants['FAILED'],
            'PREEMPTING': cls.__constants['PREEMPTING'],
            'INVALID_ID': cls.__constants['INVALID_ID'],
            'EXCEPTION': cls.__constants['EXCEPTION'],
            'GOAL_SENDING': cls.__constants['GOAL_SENDING'],
            'IDLE': cls.__constants['IDLE'],
        }

    @property
    def SUCCESS(self):
        """Message constant 'SUCCESS'."""
        return Metaclass_ArmGoalStatus.__constants['SUCCESS']

    @property
    def CANCELLING(self):
        """Message constant 'CANCELLING'."""
        return Metaclass_ArmGoalStatus.__constants['CANCELLING']

    @property
    def CANCEL_SUCCESS(self):
        """Message constant 'CANCEL_SUCCESS'."""
        return Metaclass_ArmGoalStatus.__constants['CANCEL_SUCCESS']

    @property
    def CANCEL_FAILED(self):
        """Message constant 'CANCEL_FAILED'."""
        return Metaclass_ArmGoalStatus.__constants['CANCEL_FAILED']

    @property
    def ABORT_RECEIVED(self):
        """Message constant 'ABORT_RECEIVED'."""
        return Metaclass_ArmGoalStatus.__constants['ABORT_RECEIVED']

    @property
    def GOAL_ACCEPTED(self):
        """Message constant 'GOAL_ACCEPTED'."""
        return Metaclass_ArmGoalStatus.__constants['GOAL_ACCEPTED']

    @property
    def GOAL_REJECTED(self):
        """Message constant 'GOAL_REJECTED'."""
        return Metaclass_ArmGoalStatus.__constants['GOAL_REJECTED']

    @property
    def FAILED(self):
        """Message constant 'FAILED'."""
        return Metaclass_ArmGoalStatus.__constants['FAILED']

    @property
    def PREEMPTING(self):
        """Message constant 'PREEMPTING'."""
        return Metaclass_ArmGoalStatus.__constants['PREEMPTING']

    @property
    def INVALID_ID(self):
        """Message constant 'INVALID_ID'."""
        return Metaclass_ArmGoalStatus.__constants['INVALID_ID']

    @property
    def EXCEPTION(self):
        """Message constant 'EXCEPTION'."""
        return Metaclass_ArmGoalStatus.__constants['EXCEPTION']

    @property
    def GOAL_SENDING(self):
        """Message constant 'GOAL_SENDING'."""
        return Metaclass_ArmGoalStatus.__constants['GOAL_SENDING']

    @property
    def IDLE(self):
        """Message constant 'IDLE'."""
        return Metaclass_ArmGoalStatus.__constants['IDLE']


class ArmGoalStatus(metaclass=Metaclass_ArmGoalStatus):
    """
    Message class 'ArmGoalStatus'.

    Constants:
      SUCCESS
      CANCELLING
      CANCEL_SUCCESS
      CANCEL_FAILED
      ABORT_RECEIVED
      GOAL_ACCEPTED
      GOAL_REJECTED
      FAILED
      PREEMPTING
      INVALID_ID
      EXCEPTION
      GOAL_SENDING
      IDLE
    """

    __slots__ = [
        '_status',
    ]

    _fields_and_field_types = {
        'status': 'uint8',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.status = kwargs.get('status', int())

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
            assert value >= 0 and value < 256, \
                "The 'status' field must be an unsigned integer in [0, 255]"
        self._status = value

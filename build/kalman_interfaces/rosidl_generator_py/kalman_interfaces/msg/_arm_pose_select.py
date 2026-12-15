# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/ArmPoseSelect.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArmPoseSelect(type):
    """Metaclass of message 'ArmPoseSelect'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'RESET_4_AND_6': 0,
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
                'kalman_interfaces.msg.ArmPoseSelect')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arm_pose_select
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arm_pose_select
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arm_pose_select
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arm_pose_select
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arm_pose_select

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'RESET_4_AND_6': cls.__constants['RESET_4_AND_6'],
        }

    @property
    def RESET_4_AND_6(self):
        """Message constant 'RESET_4_AND_6'."""
        return Metaclass_ArmPoseSelect.__constants['RESET_4_AND_6']


class ArmPoseSelect(metaclass=Metaclass_ArmPoseSelect):
    """
    Message class 'ArmPoseSelect'.

    Constants:
      RESET_4_AND_6
    """

    __slots__ = [
        '_pose_id',
    ]

    _fields_and_field_types = {
        'pose_id': 'uint8',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.pose_id = kwargs.get('pose_id', int())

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
        if self.pose_id != other.pose_id:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def pose_id(self):
        """Message field 'pose_id'."""
        return self._pose_id

    @pose_id.setter
    def pose_id(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'pose_id' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'pose_id' field must be an unsigned integer in [0, 255]"
        self._pose_id = value

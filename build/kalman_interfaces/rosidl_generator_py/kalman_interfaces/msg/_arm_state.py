# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/ArmState.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArmState(type):
    """Metaclass of message 'ArmState'."""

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
                'kalman_interfaces.msg.ArmState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arm_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arm_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arm_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arm_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arm_state

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ArmState(metaclass=Metaclass_ArmState):
    """Message class 'ArmState'."""

    __slots__ = [
        '_servo_status',
        '_joint_1',
        '_joint_2',
        '_joint_3',
        '_joint_4',
        '_joint_5',
        '_joint_6',
        '_gripper_moving_joint',
        '_collision_velocity_factor',
    ]

    _fields_and_field_types = {
        'servo_status': 'string',
        'joint_1': 'double',
        'joint_2': 'double',
        'joint_3': 'double',
        'joint_4': 'double',
        'joint_5': 'double',
        'joint_6': 'double',
        'gripper_moving_joint': 'double',
        'collision_velocity_factor': 'double',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.servo_status = kwargs.get('servo_status', str())
        self.joint_1 = kwargs.get('joint_1', float())
        self.joint_2 = kwargs.get('joint_2', float())
        self.joint_3 = kwargs.get('joint_3', float())
        self.joint_4 = kwargs.get('joint_4', float())
        self.joint_5 = kwargs.get('joint_5', float())
        self.joint_6 = kwargs.get('joint_6', float())
        self.gripper_moving_joint = kwargs.get('gripper_moving_joint', float())
        self.collision_velocity_factor = kwargs.get('collision_velocity_factor', float())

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
        if self.servo_status != other.servo_status:
            return False
        if self.joint_1 != other.joint_1:
            return False
        if self.joint_2 != other.joint_2:
            return False
        if self.joint_3 != other.joint_3:
            return False
        if self.joint_4 != other.joint_4:
            return False
        if self.joint_5 != other.joint_5:
            return False
        if self.joint_6 != other.joint_6:
            return False
        if self.gripper_moving_joint != other.gripper_moving_joint:
            return False
        if self.collision_velocity_factor != other.collision_velocity_factor:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def servo_status(self):
        """Message field 'servo_status'."""
        return self._servo_status

    @servo_status.setter
    def servo_status(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'servo_status' field must be of type 'str'"
        self._servo_status = value

    @builtins.property
    def joint_1(self):
        """Message field 'joint_1'."""
        return self._joint_1

    @joint_1.setter
    def joint_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_1' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_1' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_1 = value

    @builtins.property
    def joint_2(self):
        """Message field 'joint_2'."""
        return self._joint_2

    @joint_2.setter
    def joint_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_2' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_2' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_2 = value

    @builtins.property
    def joint_3(self):
        """Message field 'joint_3'."""
        return self._joint_3

    @joint_3.setter
    def joint_3(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_3' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_3' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_3 = value

    @builtins.property
    def joint_4(self):
        """Message field 'joint_4'."""
        return self._joint_4

    @joint_4.setter
    def joint_4(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_4' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_4' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_4 = value

    @builtins.property
    def joint_5(self):
        """Message field 'joint_5'."""
        return self._joint_5

    @joint_5.setter
    def joint_5(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_5' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_5' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_5 = value

    @builtins.property
    def joint_6(self):
        """Message field 'joint_6'."""
        return self._joint_6

    @joint_6.setter
    def joint_6(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'joint_6' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'joint_6' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._joint_6 = value

    @builtins.property
    def gripper_moving_joint(self):
        """Message field 'gripper_moving_joint'."""
        return self._gripper_moving_joint

    @gripper_moving_joint.setter
    def gripper_moving_joint(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gripper_moving_joint' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gripper_moving_joint' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gripper_moving_joint = value

    @builtins.property
    def collision_velocity_factor(self):
        """Message field 'collision_velocity_factor'."""
        return self._collision_velocity_factor

    @collision_velocity_factor.setter
    def collision_velocity_factor(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'collision_velocity_factor' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'collision_velocity_factor' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._collision_velocity_factor = value

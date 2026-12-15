# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:msg/MasterMessage.idl
# generated code does not contain a copyright notice


# Import statements for member types

# Member 'data'
import array  # noqa: E402, I100

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_MasterMessage(type):
    """Metaclass of message 'MasterMessage'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'AUTONOMY_SWITCH': 32,
        'MOTOR_SET_WHEELS': 64,
        'MOTOR_GET_TEMPERATURE': 66,
        'MOTOR_SET_ESTOP': 67,
        'MOTOR_GET_ESTOP': 69,
        'MOTOR_GET_WHEELS': 79,
        'SERVO_SET': 80,
        'SAND_STORAGE_CMD': 83,
        'PH_RAIL': 83,
        'SCALE_REQ': 87,
        'PH_RES': 92,
        'SCALE_RES': 91,
        'PH_REQ': 89,
        'LASER_DIST': 90,
        'TO_UNIVERSAL': 94,
        'UEUOS_SET_STATE': 112,
        'UEUOS_SET_COLOR': 113,
        'UEUOS_SET_EFFECT': 114,
        'GS_TO_PC': 128,
        'PC_TO_GS': 129,
        'GS_TO_ESP': 132,
        'ESP_TO_GS': 133,
        'GS_TO_ARM': 134,
        'ARM_TO_GS': 135,
        'FEED_SET_CAMERA': 177,
        'FEED_SET_CHANNEL': 178,
        'FEED_SET_POWER': 179,
        'ARM_SEND_SPACEMOUSE': 180,
        'CAM_2DOF_SET': 191,
        'DRILL_ARM': 208,
        'DRILL_B_BRIDGE_SET': 209,
        'DRILL_C_BRIDGE_SET': 210,
        'DRILL_SET_DRILL_GEAR': 211,
        'DRILL_AUTONOMY': 213,
        'DRILL_TELEMETRY': 214,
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
                'kalman_interfaces.msg.MasterMessage')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__master_message
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__master_message
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__master_message
            cls._TYPE_SUPPORT = module.type_support_msg__msg__master_message
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__master_message

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'AUTONOMY_SWITCH': cls.__constants['AUTONOMY_SWITCH'],
            'MOTOR_SET_WHEELS': cls.__constants['MOTOR_SET_WHEELS'],
            'MOTOR_GET_TEMPERATURE': cls.__constants['MOTOR_GET_TEMPERATURE'],
            'MOTOR_SET_ESTOP': cls.__constants['MOTOR_SET_ESTOP'],
            'MOTOR_GET_ESTOP': cls.__constants['MOTOR_GET_ESTOP'],
            'MOTOR_GET_WHEELS': cls.__constants['MOTOR_GET_WHEELS'],
            'SERVO_SET': cls.__constants['SERVO_SET'],
            'SAND_STORAGE_CMD': cls.__constants['SAND_STORAGE_CMD'],
            'PH_RAIL': cls.__constants['PH_RAIL'],
            'SCALE_REQ': cls.__constants['SCALE_REQ'],
            'PH_RES': cls.__constants['PH_RES'],
            'SCALE_RES': cls.__constants['SCALE_RES'],
            'PH_REQ': cls.__constants['PH_REQ'],
            'LASER_DIST': cls.__constants['LASER_DIST'],
            'TO_UNIVERSAL': cls.__constants['TO_UNIVERSAL'],
            'UEUOS_SET_STATE': cls.__constants['UEUOS_SET_STATE'],
            'UEUOS_SET_COLOR': cls.__constants['UEUOS_SET_COLOR'],
            'UEUOS_SET_EFFECT': cls.__constants['UEUOS_SET_EFFECT'],
            'GS_TO_PC': cls.__constants['GS_TO_PC'],
            'PC_TO_GS': cls.__constants['PC_TO_GS'],
            'GS_TO_ESP': cls.__constants['GS_TO_ESP'],
            'ESP_TO_GS': cls.__constants['ESP_TO_GS'],
            'GS_TO_ARM': cls.__constants['GS_TO_ARM'],
            'ARM_TO_GS': cls.__constants['ARM_TO_GS'],
            'FEED_SET_CAMERA': cls.__constants['FEED_SET_CAMERA'],
            'FEED_SET_CHANNEL': cls.__constants['FEED_SET_CHANNEL'],
            'FEED_SET_POWER': cls.__constants['FEED_SET_POWER'],
            'ARM_SEND_SPACEMOUSE': cls.__constants['ARM_SEND_SPACEMOUSE'],
            'CAM_2DOF_SET': cls.__constants['CAM_2DOF_SET'],
            'DRILL_ARM': cls.__constants['DRILL_ARM'],
            'DRILL_B_BRIDGE_SET': cls.__constants['DRILL_B_BRIDGE_SET'],
            'DRILL_C_BRIDGE_SET': cls.__constants['DRILL_C_BRIDGE_SET'],
            'DRILL_SET_DRILL_GEAR': cls.__constants['DRILL_SET_DRILL_GEAR'],
            'DRILL_AUTONOMY': cls.__constants['DRILL_AUTONOMY'],
            'DRILL_TELEMETRY': cls.__constants['DRILL_TELEMETRY'],
        }

    @property
    def AUTONOMY_SWITCH(self):
        """Message constant 'AUTONOMY_SWITCH'."""
        return Metaclass_MasterMessage.__constants['AUTONOMY_SWITCH']

    @property
    def MOTOR_SET_WHEELS(self):
        """Message constant 'MOTOR_SET_WHEELS'."""
        return Metaclass_MasterMessage.__constants['MOTOR_SET_WHEELS']

    @property
    def MOTOR_GET_TEMPERATURE(self):
        """Message constant 'MOTOR_GET_TEMPERATURE'."""
        return Metaclass_MasterMessage.__constants['MOTOR_GET_TEMPERATURE']

    @property
    def MOTOR_SET_ESTOP(self):
        """Message constant 'MOTOR_SET_ESTOP'."""
        return Metaclass_MasterMessage.__constants['MOTOR_SET_ESTOP']

    @property
    def MOTOR_GET_ESTOP(self):
        """Message constant 'MOTOR_GET_ESTOP'."""
        return Metaclass_MasterMessage.__constants['MOTOR_GET_ESTOP']

    @property
    def MOTOR_GET_WHEELS(self):
        """Message constant 'MOTOR_GET_WHEELS'."""
        return Metaclass_MasterMessage.__constants['MOTOR_GET_WHEELS']

    @property
    def SERVO_SET(self):
        """Message constant 'SERVO_SET'."""
        return Metaclass_MasterMessage.__constants['SERVO_SET']

    @property
    def SAND_STORAGE_CMD(self):
        """Message constant 'SAND_STORAGE_CMD'."""
        return Metaclass_MasterMessage.__constants['SAND_STORAGE_CMD']

    @property
    def PH_RAIL(self):
        """Message constant 'PH_RAIL'."""
        return Metaclass_MasterMessage.__constants['PH_RAIL']

    @property
    def SCALE_REQ(self):
        """Message constant 'SCALE_REQ'."""
        return Metaclass_MasterMessage.__constants['SCALE_REQ']

    @property
    def PH_RES(self):
        """Message constant 'PH_RES'."""
        return Metaclass_MasterMessage.__constants['PH_RES']

    @property
    def SCALE_RES(self):
        """Message constant 'SCALE_RES'."""
        return Metaclass_MasterMessage.__constants['SCALE_RES']

    @property
    def PH_REQ(self):
        """Message constant 'PH_REQ'."""
        return Metaclass_MasterMessage.__constants['PH_REQ']

    @property
    def LASER_DIST(self):
        """Message constant 'LASER_DIST'."""
        return Metaclass_MasterMessage.__constants['LASER_DIST']

    @property
    def TO_UNIVERSAL(self):
        """Message constant 'TO_UNIVERSAL'."""
        return Metaclass_MasterMessage.__constants['TO_UNIVERSAL']

    @property
    def UEUOS_SET_STATE(self):
        """Message constant 'UEUOS_SET_STATE'."""
        return Metaclass_MasterMessage.__constants['UEUOS_SET_STATE']

    @property
    def UEUOS_SET_COLOR(self):
        """Message constant 'UEUOS_SET_COLOR'."""
        return Metaclass_MasterMessage.__constants['UEUOS_SET_COLOR']

    @property
    def UEUOS_SET_EFFECT(self):
        """Message constant 'UEUOS_SET_EFFECT'."""
        return Metaclass_MasterMessage.__constants['UEUOS_SET_EFFECT']

    @property
    def GS_TO_PC(self):
        """Message constant 'GS_TO_PC'."""
        return Metaclass_MasterMessage.__constants['GS_TO_PC']

    @property
    def PC_TO_GS(self):
        """Message constant 'PC_TO_GS'."""
        return Metaclass_MasterMessage.__constants['PC_TO_GS']

    @property
    def GS_TO_ESP(self):
        """Message constant 'GS_TO_ESP'."""
        return Metaclass_MasterMessage.__constants['GS_TO_ESP']

    @property
    def ESP_TO_GS(self):
        """Message constant 'ESP_TO_GS'."""
        return Metaclass_MasterMessage.__constants['ESP_TO_GS']

    @property
    def GS_TO_ARM(self):
        """Message constant 'GS_TO_ARM'."""
        return Metaclass_MasterMessage.__constants['GS_TO_ARM']

    @property
    def ARM_TO_GS(self):
        """Message constant 'ARM_TO_GS'."""
        return Metaclass_MasterMessage.__constants['ARM_TO_GS']

    @property
    def FEED_SET_CAMERA(self):
        """Message constant 'FEED_SET_CAMERA'."""
        return Metaclass_MasterMessage.__constants['FEED_SET_CAMERA']

    @property
    def FEED_SET_CHANNEL(self):
        """Message constant 'FEED_SET_CHANNEL'."""
        return Metaclass_MasterMessage.__constants['FEED_SET_CHANNEL']

    @property
    def FEED_SET_POWER(self):
        """Message constant 'FEED_SET_POWER'."""
        return Metaclass_MasterMessage.__constants['FEED_SET_POWER']

    @property
    def ARM_SEND_SPACEMOUSE(self):
        """Message constant 'ARM_SEND_SPACEMOUSE'."""
        return Metaclass_MasterMessage.__constants['ARM_SEND_SPACEMOUSE']

    @property
    def CAM_2DOF_SET(self):
        """Message constant 'CAM_2DOF_SET'."""
        return Metaclass_MasterMessage.__constants['CAM_2DOF_SET']

    @property
    def DRILL_ARM(self):
        """Message constant 'DRILL_ARM'."""
        return Metaclass_MasterMessage.__constants['DRILL_ARM']

    @property
    def DRILL_B_BRIDGE_SET(self):
        """Message constant 'DRILL_B_BRIDGE_SET'."""
        return Metaclass_MasterMessage.__constants['DRILL_B_BRIDGE_SET']

    @property
    def DRILL_C_BRIDGE_SET(self):
        """Message constant 'DRILL_C_BRIDGE_SET'."""
        return Metaclass_MasterMessage.__constants['DRILL_C_BRIDGE_SET']

    @property
    def DRILL_SET_DRILL_GEAR(self):
        """Message constant 'DRILL_SET_DRILL_GEAR'."""
        return Metaclass_MasterMessage.__constants['DRILL_SET_DRILL_GEAR']

    @property
    def DRILL_AUTONOMY(self):
        """Message constant 'DRILL_AUTONOMY'."""
        return Metaclass_MasterMessage.__constants['DRILL_AUTONOMY']

    @property
    def DRILL_TELEMETRY(self):
        """Message constant 'DRILL_TELEMETRY'."""
        return Metaclass_MasterMessage.__constants['DRILL_TELEMETRY']


class MasterMessage(metaclass=Metaclass_MasterMessage):
    """
    Message class 'MasterMessage'.

    Constants:
      AUTONOMY_SWITCH
      MOTOR_SET_WHEELS
      MOTOR_GET_TEMPERATURE
      MOTOR_SET_ESTOP
      MOTOR_GET_ESTOP
      MOTOR_GET_WHEELS
      SERVO_SET
      SAND_STORAGE_CMD
      PH_RAIL
      SCALE_REQ
      PH_RES
      SCALE_RES
      PH_REQ
      LASER_DIST
      TO_UNIVERSAL
      UEUOS_SET_STATE
      UEUOS_SET_COLOR
      UEUOS_SET_EFFECT
      GS_TO_PC
      PC_TO_GS
      GS_TO_ESP
      ESP_TO_GS
      GS_TO_ARM
      ARM_TO_GS
      FEED_SET_CAMERA
      FEED_SET_CHANNEL
      FEED_SET_POWER
      ARM_SEND_SPACEMOUSE
      CAM_2DOF_SET
      DRILL_ARM
      DRILL_B_BRIDGE_SET
      DRILL_C_BRIDGE_SET
      DRILL_SET_DRILL_GEAR
      DRILL_AUTONOMY
      DRILL_TELEMETRY
    """

    __slots__ = [
        '_cmd',
        '_data',
    ]

    _fields_and_field_types = {
        'cmd': 'uint8',
        'data': 'sequence<uint8>',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.BasicType('uint8')),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.cmd = kwargs.get('cmd', int())
        self.data = array.array('B', kwargs.get('data', []))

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
        if self.cmd != other.cmd:
            return False
        if self.data != other.data:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def cmd(self):
        """Message field 'cmd'."""
        return self._cmd

    @cmd.setter
    def cmd(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'cmd' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'cmd' field must be an unsigned integer in [0, 255]"
        self._cmd = value

    @builtins.property
    def data(self):
        """Message field 'data'."""
        return self._data

    @data.setter
    def data(self, value):
        if isinstance(value, array.array):
            assert value.typecode == 'B', \
                "The 'data' array.array() must have the type code of 'B'"
            self._data = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 all(isinstance(v, int) for v in value) and
                 all(val >= 0 and val < 256 for val in value)), \
                "The 'data' field must be a set or sequence and each value of type 'int' and each unsigned integer in [0, 255]"
        self._data = array.array('B', value)

# generated from rosidl_generator_py/resource/_idl.py.em
# with input from kalman_interfaces:srv/ReadPkgConfigFile.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ReadPkgConfigFile_Request(type):
    """Metaclass of message 'ReadPkgConfigFile_Request'."""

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
                'kalman_interfaces.srv.ReadPkgConfigFile_Request')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__srv__read_pkg_config_file__request
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__srv__read_pkg_config_file__request
            cls._CONVERT_TO_PY = module.convert_to_py_msg__srv__read_pkg_config_file__request
            cls._TYPE_SUPPORT = module.type_support_msg__srv__read_pkg_config_file__request
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__srv__read_pkg_config_file__request

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ReadPkgConfigFile_Request(metaclass=Metaclass_ReadPkgConfigFile_Request):
    """Message class 'ReadPkgConfigFile_Request'."""

    __slots__ = [
        '_pkg',
        '_path',
    ]

    _fields_and_field_types = {
        'pkg': 'string',
        'path': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.pkg = kwargs.get('pkg', str())
        self.path = kwargs.get('path', str())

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
        if self.pkg != other.pkg:
            return False
        if self.path != other.path:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def pkg(self):
        """Message field 'pkg'."""
        return self._pkg

    @pkg.setter
    def pkg(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'pkg' field must be of type 'str'"
        self._pkg = value

    @builtins.property
    def path(self):
        """Message field 'path'."""
        return self._path

    @path.setter
    def path(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'path' field must be of type 'str'"
        self._path = value


# Import statements for member types

# already imported above
# import builtins

# already imported above
# import rosidl_parser.definition


class Metaclass_ReadPkgConfigFile_Response(type):
    """Metaclass of message 'ReadPkgConfigFile_Response'."""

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
                'kalman_interfaces.srv.ReadPkgConfigFile_Response')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__srv__read_pkg_config_file__response
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__srv__read_pkg_config_file__response
            cls._CONVERT_TO_PY = module.convert_to_py_msg__srv__read_pkg_config_file__response
            cls._TYPE_SUPPORT = module.type_support_msg__srv__read_pkg_config_file__response
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__srv__read_pkg_config_file__response

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ReadPkgConfigFile_Response(metaclass=Metaclass_ReadPkgConfigFile_Response):
    """Message class 'ReadPkgConfigFile_Response'."""

    __slots__ = [
        '_content',
        '_success',
    ]

    _fields_and_field_types = {
        'content': 'string',
        'success': 'boolean',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.content = kwargs.get('content', str())
        self.success = kwargs.get('success', bool())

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
        if self.content != other.content:
            return False
        if self.success != other.success:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def content(self):
        """Message field 'content'."""
        return self._content

    @content.setter
    def content(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'content' field must be of type 'str'"
        self._content = value

    @builtins.property
    def success(self):
        """Message field 'success'."""
        return self._success

    @success.setter
    def success(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'success' field must be of type 'bool'"
        self._success = value


class Metaclass_ReadPkgConfigFile(type):
    """Metaclass of service 'ReadPkgConfigFile'."""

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
                'kalman_interfaces.srv.ReadPkgConfigFile')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._TYPE_SUPPORT = module.type_support_srv__srv__read_pkg_config_file

            from kalman_interfaces.srv import _read_pkg_config_file
            if _read_pkg_config_file.Metaclass_ReadPkgConfigFile_Request._TYPE_SUPPORT is None:
                _read_pkg_config_file.Metaclass_ReadPkgConfigFile_Request.__import_type_support__()
            if _read_pkg_config_file.Metaclass_ReadPkgConfigFile_Response._TYPE_SUPPORT is None:
                _read_pkg_config_file.Metaclass_ReadPkgConfigFile_Response.__import_type_support__()


class ReadPkgConfigFile(metaclass=Metaclass_ReadPkgConfigFile):
    from kalman_interfaces.srv._read_pkg_config_file import ReadPkgConfigFile_Request as Request
    from kalman_interfaces.srv._read_pkg_config_file import ReadPkgConfigFile_Response as Response

    def __init__(self):
        raise NotImplementedError('Service classes can not be instantiated')

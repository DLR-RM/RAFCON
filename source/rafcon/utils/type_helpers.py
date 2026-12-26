# Copyright (C) 2015-2018 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Contributors:
# Annika Wollschlaeger <annika.wollschlaeger@dlr.de>
# Benno Voggenreiter <benno.voggenreiter@dlr.de>
# Franz Steinmetz <franz.steinmetz@dlr.de>
# Mahmoud Akl <mahmoud.akl@dlr.de>
# Rico Belder <rico.belder@dlr.de>
# Sebastian Brunner <sebastian.brunner@dlr.de>

"""
.. module:: type_helpers
   :synopsis: A module holding all utility functions for converting types

"""

from pydoc import locate, ErrorDuringImport
from inspect import isclass
import sys

from rafcon.utils import generic_types


def convert_string_to_type(string_value, allowed_types=None, allow_untrusted_types=None):
    """Converts a string into a type, class, or normalized parameterized generic alias.

    :param string_value: the string or type to be converted, e.g. "int" or "list[str]"
    :param dict | None allowed_types: optional allowlist mapping for generic type expressions
    :param bool | None allow_untrusted_types: optional override for ALLOW_UNTRUSTED_DATA_TYPES
    :return: The type or ``types.GenericAlias`` derived from string_value
    """
    # If the parameter is already a type, return it
    if string_value in ['None', type(None).__name__]:
        return type(None)
    if isinstance(string_value, type) or isclass(string_value):
        return string_value
    if generic_types.is_parameterized_type(string_value) or generic_types.get_origin(string_value) is not None:
        return generic_types.normalize_generic_type(
            string_value,
            allowed_types=allowed_types,
            allow_untrusted_types=allow_untrusted_types,
        )
    if generic_types.contains_type_parameters(string_value):
        return generic_types.parse_generic_type(
            string_value,
            allowed_types=allowed_types,
            allow_untrusted_types=allow_untrusted_types,
        )

    # Get object associated with string
    # First check whether we are having a built in type (int, str, etc)
    import builtins as builtins23
    if hasattr(builtins23, string_value):
        obj = getattr(builtins23, string_value)
        if type(obj) is type:
            return obj
    # If not, try to locate the module
    try:
        obj = locate(string_value)
    except ErrorDuringImport as e:
        raise ValueError("Unknown type '{0}'".format(e))

    # Check whether object is a type
    if type(obj) is type:
        return locate(string_value)

    # Check whether object is a class
    if isclass(obj):
        return obj

    # Raise error if none is the case
    raise ValueError("Unknown type '{0}'".format(string_value))


def convert_string_value_to_type_value(string_value, data_type):
    """Helper function to convert a given string to a given data type

    NOTE: In the special case of the string_value being a reference to a GVM variable as $key,
    returns the variable unchanged because the GVM can be of any type.

    :param str string_value: the string to convert
    :param type data_type: the target data type
    :return: the converted value
    """
    from ast import literal_eval
    try:
        if len(string_value) > 1 and string_value[0] == '$':
            converted_value = str(string_value)
        elif generic_types.is_parameterized_type(data_type):
            return generic_types.convert_string_to_generic_value(string_value, data_type)
        elif data_type in (str, type(None)):
            converted_value = str(string_value)
        elif data_type == int:
            converted_value = int(string_value)
        elif data_type == float:
            converted_value = float(string_value)
        elif data_type == bool:
            converted_value = bool(literal_eval(string_value))
        elif data_type in (list, dict, tuple):
            converted_value = literal_eval(string_value)
            if type(converted_value) != data_type:
                raise ValueError("Invalid syntax: {0}".format(string_value))
        elif data_type == object:
            try:
                converted_value = literal_eval(string_value)
            except (ValueError, SyntaxError):
                converted_value = literal_eval('"' + string_value + '"')
        elif isinstance(data_type, type):  # Try native type conversion
            converted_value = data_type(string_value)
        elif isclass(data_type):  # Call class constructor
            converted_value = data_type(string_value)
        else:
            raise ValueError("No conversion from string '{0}' to data type '{1}' defined".format(
                string_value, generic_types.format_type_name(data_type)))
    except (ValueError, SyntaxError, TypeError) as e:
        raise AttributeError("Can't convert '{0}' to type '{1}': {2}".format(
            string_value, generic_types.format_type_name(data_type), e))
    return converted_value


def type_inherits_of_type(inheriting_type, base_type):
    """Checks whether inheriting_type is compatible with (inherits from) base_type.

    Supports parameterized generic types with directional compatibility
    (e.g. ``list[int]`` -> ``list`` is allowed; ``list`` -> ``list[int]`` is rejected).

    :param inheriting_type: source type or generic alias
    :param base_type: target type or generic alias
    :return: True if inheriting_type is compatible with base_type
    """
    return generic_types.is_type_compatible(inheriting_type, base_type)

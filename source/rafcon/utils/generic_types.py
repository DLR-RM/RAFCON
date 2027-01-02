# Copyright (C) 2014-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Code creation and review were performed with the assistance of generative AI.

"""
.. module:: generic_types
   :synopsis: Safe AST parsing, formatting, allowlist checking, recursive validation,
              and directional compatibility for parameterized Python generic types.
"""

import ast
import builtins
from functools import lru_cache
from inspect import isclass
from pydoc import ErrorDuringImport, locate
import types
from typing import get_args, get_origin

SUPPORTED_GENERIC_CONTAINERS = (list, dict, tuple, set, frozenset)
_SINGLE_ARG_CONTAINERS = (list, set, frozenset)
_BUILTIN_MODULES = frozenset(('builtins', '__builtin__'))
_NONE_TYPE = type(None)
_MAX_TYPE_DEPTH = 32

_TYPING_CONTAINER_ALIASES = {
    'typing.List': list,
    'typing.Dict': dict,
    'typing.Tuple': tuple,
    'typing.Set': set,
    'typing.FrozenSet': frozenset,
}

_SUPPORTED_CONTAINERS_MSG = "list, dict, tuple, set, frozenset"
_KEY_SENTINEL = object()
_SET_ELEM_SENTINEL = object()


def _get_default_allowed_types():
    from rafcon.utils.storage_utils import get_allowed_types
    return get_allowed_types()


def _resolve_allow_untrusted_types(allow_untrusted_types):
    if allow_untrusted_types is not None:
        return bool(allow_untrusted_types)
    from rafcon.core.config import global_config
    return bool(global_config.get_config_value("ALLOW_UNTRUSTED_DATA_TYPES", False))


def _is_plain_type_compatible(data_type):
    return type(data_type) is type


def is_parameterized_type(data_type):
    """Return True if ``data_type`` is a parameterized generic type (e.g. ``list[str]``)."""
    if _is_plain_type_compatible(data_type):
        return False
    origin = get_origin(data_type)
    if origin is None:
        return False
    if not get_args(data_type) and not isinstance(data_type, types.GenericAlias):
        return False
    return True


def contains_type_parameters(value):
    """Return True if ``value`` is a string containing generic brackets ``[``."""
    return isinstance(value, str) and '[' in value


def format_type_name(data_type):
    """Return the canonical human-readable and serializable name for a type or generic alias.

    Built-in types omit their module prefix (e.g. ``"int"``, ``"list[str]"``,
    ``"tuple[float, float, float]"``). Custom types are module-qualified
    (e.g. ``"list[my_pkg.MyClass]"``) so they can be reliably resolved when reloaded.
    """
    if data_type is None or data_type is _NONE_TYPE:
        return 'NoneType'

    origin = get_origin(data_type)
    if origin is not None:
        args = get_args(data_type)
        origin_name = format_type_name(origin)
        if origin is tuple and not args:
            return f"{origin_name}[()]"
        formatted_args = ", ".join("..." if arg is Ellipsis else format_type_name(arg) for arg in args)
        return f"{origin_name}[{formatted_args}]"

    if isinstance(data_type, type) or isclass(data_type):
        module = getattr(data_type, '__module__', '')
        if module in _BUILTIN_MODULES:
            return data_type.__name__
        qualname = getattr(data_type, '__qualname__', data_type.__name__)
        return f"{module}.{qualname}" if module else qualname

    return getattr(data_type, '__name__', str(data_type))


def serialize_data_type(data_type):
    """Serialize parameterized types to canonical strings; keep plain types untouched."""
    if is_parameterized_type(data_type):
        return format_type_name(data_type)
    return data_type


@lru_cache(maxsize=512)
def _parse_type_ast(type_expr):
    """Parse a type expression into an immutable AST-derived tuple structure (cached)."""
    expr = type_expr.strip()
    if not expr:
        raise ValueError("Empty type expression.")
    try:
        tree = ast.parse(expr, mode='eval')
    except SyntaxError as exc:
        raise ValueError(f"Invalid type expression '{type_expr}': {exc.msg}") from exc
    return _ast_node_to_spec(tree.body, type_expr, depth=0)


def _extract_dotted_name(node, full_expr):
    parts = []
    current = node
    while isinstance(current, ast.Attribute):
        parts.append(current.attr)
        current = current.value
    if not isinstance(current, ast.Name):
        raise ValueError(
            f"Invalid type expression '{full_expr}': expected a type name or dotted class path."
        )
    parts.append(current.id)
    parts.reverse()
    return '.'.join(parts)


def _ast_node_to_spec(node, full_expr, depth):
    if depth > _MAX_TYPE_DEPTH:
        raise ValueError(
            f"Type expression '{full_expr}' exceeds maximum nesting depth of {_MAX_TYPE_DEPTH}."
        )
    if isinstance(node, ast.Name):
        return ('name', node.id)
    if isinstance(node, ast.Attribute):
        return ('name', _extract_dotted_name(node, full_expr))
    if isinstance(node, ast.Constant):
        if node.value is None:
            return ('none',)
        if node.value is Ellipsis:
            return ('ellipsis',)
        raise ValueError(
            f"Unsupported literal {node.value!r} in type expression '{full_expr}'. "
            "Use type names such as int, str, float, list[str], or tuple[float, ...]."
        )
    if isinstance(node, ast.Subscript):
        if not isinstance(node.value, (ast.Name, ast.Attribute)):
            raise ValueError(
                f"Invalid parameterized base in type expression '{full_expr}'."
            )
        base_name = _extract_dotted_name(node.value, full_expr)
        slice_node = node.slice
        if isinstance(slice_node, ast.Tuple):
            arg_specs = tuple(_ast_node_to_spec(elt, full_expr, depth + 1) for elt in slice_node.elts)
        else:
            arg_specs = (_ast_node_to_spec(slice_node, full_expr, depth + 1),)
        return ('sub', base_name, arg_specs)
    raise ValueError(
        f"Unsupported syntax in type expression '{full_expr}': only type names, "
        f"dotted class paths, and parameterized containers ({_SUPPORTED_CONTAINERS_MSG}) are allowed."
    )


def _lookup_in_allowed_types(name, allowed_types):
    if name in allowed_types:
        return allowed_types[name]
    builtin_key = f"builtins.{name}"
    if builtin_key in allowed_types:
        return allowed_types[builtin_key]
    legacy_key = f"__builtin__.{name}"
    if legacy_key in allowed_types:
        return allowed_types[legacy_key]
    return None


def _resolve_leaf_type(name, allowed_types, allow_untrusted, full_expr):
    if name in ('None', 'NoneType'):
        return _NONE_TYPE

    if allowed_types is not None:
        resolved = _lookup_in_allowed_types(name, allowed_types)
        if resolved is not None:
            return resolved

    if not allow_untrusted:
        raise ValueError(
            f"Type '{name}' in '{full_expr}' is not in the allowed data types list. "
            "Add it to the allowlist or enable 'ALLOW_UNTRUSTED_DATA_TYPES' in the core configuration."
        )

    if '.' not in name and hasattr(builtins, name):
        obj = getattr(builtins, name)
        if type(obj) is type:
            return obj

    try:
        obj = locate(name)
    except ErrorDuringImport as exc:
        raise ValueError(f"Could not import type '{name}' in '{full_expr}': {exc}") from exc

    if type(obj) is type or isclass(obj):
        return obj
    raise ValueError(f"Unknown type '{name}' in '{full_expr}'.")


def _resolve_container_base(name, allowed_types, allow_untrusted, full_expr):
    if name in _TYPING_CONTAINER_ALIASES:
        canonical = _TYPING_CONTAINER_ALIASES[name]
        # Verify the underlying builtin container itself is allowed.
        if allowed_types is not None and _lookup_in_allowed_types(canonical.__name__, allowed_types) is None:
            if not allow_untrusted:
                raise ValueError(
                    f"Container type '{canonical.__name__}' in '{full_expr}' is not in the allowed data types list."
                )
        return canonical
    obj = _resolve_leaf_type(name, allowed_types, allow_untrusted, full_expr)
    if obj not in SUPPORTED_GENERIC_CONTAINERS:
        raise ValueError(
            f"Type '{name}' in '{full_expr}' does not support type parameters. "
            f"Supported parameterized containers: {_SUPPORTED_CONTAINERS_MSG}."
        )
    return obj


def _build_generic_alias(origin, args, full_expr):
    if origin in _SINGLE_ARG_CONTAINERS:
        if len(args) != 1:
            raise ValueError(
                f"Type '{origin.__name__}' expects exactly 1 type parameter, got {len(args)} (in '{full_expr}')."
            )
        if args[0] is Ellipsis:
            raise ValueError(
                f"Ellipsis '...' is only supported in variadic tuples like 'tuple[float, ...]' (in '{full_expr}')."
            )
        return types.GenericAlias(origin, args)

    if origin is dict:
        if len(args) != 2:
            raise ValueError(
                f"Type 'dict' expects exactly 2 type parameters (key, value), got {len(args)} (in '{full_expr}')."
            )
        if Ellipsis in args:
            raise ValueError(
                f"Ellipsis '...' is only supported in variadic tuples like 'tuple[float, ...]' (in '{full_expr}')."
            )
        return types.GenericAlias(dict, args)

    if origin is tuple:
        if not args:
            return types.GenericAlias(tuple, ())
        if Ellipsis in args:
            if len(args) == 2 and args[1] is Ellipsis and args[0] is not Ellipsis:
                return types.GenericAlias(tuple, args)
            raise ValueError(
                f"Invalid ellipsis usage in '{full_expr}': use 'tuple[T, ...]' for variable-length tuples."
            )
        return types.GenericAlias(tuple, args)

    raise ValueError(
        f"Type '{format_type_name(origin)}' does not support type parameters. "
        f"Supported parameterized containers: {_SUPPORTED_CONTAINERS_MSG}."
    )


def _resolve_spec(spec, allowed_types, allow_untrusted, full_expr, allow_ellipsis=False):
    kind = spec[0]
    if kind == 'none':
        return _NONE_TYPE
    if kind == 'ellipsis':
        if not allow_ellipsis:
            raise ValueError(
                f"Ellipsis '...' is only supported in variadic tuples like 'tuple[float, ...]' (in '{full_expr}')."
            )
        return Ellipsis
    if kind == 'name':
        return _resolve_leaf_type(spec[1], allowed_types, allow_untrusted, full_expr)
    if kind == 'sub':
        base_name, arg_specs = spec[1], spec[2]
        origin = _resolve_container_base(base_name, allowed_types, allow_untrusted, full_expr)
        args = tuple(
            _resolve_spec(arg_spec, allowed_types, allow_untrusted, full_expr, allow_ellipsis=(origin is tuple))
            for arg_spec in arg_specs
        )
        return _build_generic_alias(origin, args, full_expr)
    raise ValueError(f"Invalid type expression '{full_expr}'.")


def parse_generic_type(type_expr, allowed_types=None, allow_untrusted_types=None):
    """Safely parse a type expression string into a normalized type or ``types.GenericAlias``.

    :param str type_expr: Expression such as ``"list[str]"``, ``"dict[int, str]"``,
        ``"tuple[float, float, float]"``, or ``"tuple[float, ...]"``.
    :param dict | None allowed_types: Optional allowlist mapping qualified/bare names to types.
        Defaults to ``RAFCON_ALLOWED_TYPES`` from ``rafcon.utils.storage_utils``.
    :param bool | None allow_untrusted_types: Optional override for ``ALLOW_UNTRUSTED_DATA_TYPES``.
    :raises ValueError: On invalid syntax, unsupported containers/arity, or disallowed types.
    """
    if not isinstance(type_expr, str):
        raise ValueError(f"Expected a type expression string, got {type(type_expr).__name__}.")
    spec = _parse_type_ast(type_expr)
    effective_allowed = _get_default_allowed_types() if allowed_types is None else allowed_types
    effective_untrusted = _resolve_allow_untrusted_types(allow_untrusted_types)
    return _resolve_spec(spec, effective_allowed, effective_untrusted, type_expr.strip())


def normalize_generic_type(data_type, allowed_types=None, allow_untrusted_types=None):
    """Normalize a ``GenericAlias`` or ``typing`` container alias and enforce the allowlist."""
    if type(data_type) is type:
        return data_type
    origin = get_origin(data_type)
    if origin is None:
        return data_type

    full_expr = format_type_name(data_type)
    effective_allowed = _get_default_allowed_types() if allowed_types is None else allowed_types
    effective_untrusted = _resolve_allow_untrusted_types(allow_untrusted_types)

    if origin not in SUPPORTED_GENERIC_CONTAINERS:
        raise ValueError(
            f"Type '{format_type_name(origin)}' in '{full_expr}' does not support type parameters. "
            f"Supported parameterized containers: {_SUPPORTED_CONTAINERS_MSG}."
        )

    def _check_and_normalize(node):
        node_origin = get_origin(node)
        if node_origin is not None:
            if node_origin not in SUPPORTED_GENERIC_CONTAINERS:
                raise ValueError(
                    f"Type '{format_type_name(node_origin)}' in '{full_expr}' does not support type parameters. "
                    f"Supported parameterized containers: {_SUPPORTED_CONTAINERS_MSG}."
                )
            raw_args = get_args(node)
            if not raw_args and not isinstance(node, types.GenericAlias):
                return node_origin
            norm_args = tuple(
                Ellipsis if arg is Ellipsis else _NONE_TYPE if arg is None else _check_and_normalize(arg)
                for arg in raw_args
            )
            return _build_generic_alias(node_origin, norm_args, full_expr)
        if node is None or node is _NONE_TYPE:
            return _NONE_TYPE
        if isinstance(node, type) or isclass(node):
            qualname = format_type_name(node)
            if not effective_untrusted and _lookup_in_allowed_types(qualname, effective_allowed) is None:
                raise ValueError(
                    f"Type '{qualname}' in '{full_expr}' is not in the allowed data types list. "
                    "Add it to the allowlist or enable 'ALLOW_UNTRUSTED_DATA_TYPES' in the core configuration."
                )
            return node
        raise ValueError(f"Unsupported type argument {node!r} in '{full_expr}'.")

    return _check_and_normalize(data_type)


def _format_path(segments):
    if not segments:
        return ""
    parts = []
    for seg in segments:
        if isinstance(seg, tuple):
            tag = seg[0]
            if tag is _KEY_SENTINEL:
                parts.append(f"[key {seg[1]!r}]")
            elif tag is _SET_ELEM_SENTINEL:
                parts.append(f"[element {seg[1]}]")
            else:
                parts.append(f"[{seg[1]!r}]")
        else:
            parts.append(f"[{seg!r}]")
    return f"at {''.join(parts)}: "


def _find_mismatch_recursive(value, expected_type, path, strict):
    origin = get_origin(expected_type)
    if origin is None:
        if expected_type is object:
            return None
        if expected_type is _NONE_TYPE:
            if value is None:
                return None
            return f"{_format_path(path)}expected NoneType, got {type(value).__name__}"
        if strict and expected_type is int and isinstance(value, bool):
            return f"{_format_path(path)}expected int, got bool (value: {value!r})"
        if isinstance(value, expected_type):
            return None
        return f"{_format_path(path)}expected {format_type_name(expected_type)}, got {type(value).__name__}"

    if not isinstance(value, origin):
        return f"{_format_path(path)}expected {format_type_name(expected_type)}, got {type(value).__name__}"

    args = get_args(expected_type)
    if origin is list:
        elem_type = args[0]
        if elem_type is object:
            return None
        if type(elem_type) is type:
            if elem_type is int:
                for idx, elem in enumerate(value):
                    if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                        return _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
                return None
            for idx, elem in enumerate(value):
                if type(elem) is not elem_type and not isinstance(elem, elem_type):
                    return _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
            return None
        for idx, elem in enumerate(value):
            err = _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
            if err is not None:
                return err
        return None

    if origin is dict:
        key_type, val_type = args
        if type(key_type) is type and type(val_type) is type:
            check_k_int = key_type is int
            check_v_int = val_type is int
            for k, v in value.items():
                if (check_k_int and (isinstance(k, bool) or not isinstance(k, int))) or (
                    not check_k_int
                    and key_type is not object
                    and type(k) is not key_type
                    and not isinstance(k, key_type)
                ):
                    return _find_mismatch_recursive(k, key_type, path + ((_KEY_SENTINEL, k),), True)
                if (check_v_int and (isinstance(v, bool) or not isinstance(v, int))) or (
                    not check_v_int
                    and val_type is not object
                    and type(v) is not val_type
                    and not isinstance(v, val_type)
                ):
                    return _find_mismatch_recursive(v, val_type, path + (k,), True)
            return None
        for k, v in value.items():
            err = _find_mismatch_recursive(k, key_type, path + ((_KEY_SENTINEL, k),), True)
            if err is not None:
                return err
            err = _find_mismatch_recursive(v, val_type, path + (k,), True)
            if err is not None:
                return err
        return None

    if origin is tuple:
        if not args:
            if len(value) != 0:
                return (
                    f"{_format_path(path)}expected {format_type_name(expected_type)} (length 0), "
                    f"got length {len(value)}"
                )
            return None
        if len(args) == 2 and args[1] is Ellipsis:
            elem_type = args[0]
            if elem_type is object:
                return None
            if type(elem_type) is type:
                if elem_type is int:
                    for idx, elem in enumerate(value):
                        if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                            return _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
                    return None
                for idx, elem in enumerate(value):
                    if type(elem) is not elem_type and not isinstance(elem, elem_type):
                        return _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
                return None
            for idx, elem in enumerate(value):
                err = _find_mismatch_recursive(elem, elem_type, path + (idx,), True)
                if err is not None:
                    return err
            return None
        if len(value) != len(args):
            return (
                f"{_format_path(path)}expected {format_type_name(expected_type)} (length {len(args)}), "
                f"got length {len(value)}"
            )
        for idx, (elem, arg_type) in enumerate(zip(value, args)):
            err = _find_mismatch_recursive(elem, arg_type, path + (idx,), True)
            if err is not None:
                return err
        return None

    if origin is set or origin is frozenset:
        elem_type = args[0]
        if elem_type is object:
            return None
        if type(elem_type) is type:
            if elem_type is int:
                for idx, elem in enumerate(value):
                    if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                        return _find_mismatch_recursive(elem, elem_type, path + ((_SET_ELEM_SENTINEL, idx),), True)
                return None
            for idx, elem in enumerate(value):
                if type(elem) is not elem_type and not isinstance(elem, elem_type):
                    return _find_mismatch_recursive(elem, elem_type, path + ((_SET_ELEM_SENTINEL, idx),), True)
            return None
        for idx, elem in enumerate(value):
            err = _find_mismatch_recursive(elem, elem_type, path + ((_SET_ELEM_SENTINEL, idx),), True)
            if err is not None:
                return err
        return None

    return f"{_format_path(path)}unsupported generic type {format_type_name(expected_type)}"


def _always_true(_value):
    return True


@lru_cache(maxsize=512)
def _compile_validator(expected_type):
    """Compile a cached boolean fast-path validator for parameterized generic types.

    Returns ``None`` for unsupported origins so callers fall back to
    ``_find_mismatch_recursive`` for detailed error reporting.
    """
    origin = get_origin(expected_type)
    if origin is None:
        if expected_type is object:
            return _always_true
        if expected_type is _NONE_TYPE:
            return lambda v: v is None
        if expected_type is int:
            return lambda v: type(v) is int or (isinstance(v, int) and not isinstance(v, bool))
        if type(expected_type) is type:
            return lambda v, _t=expected_type: type(v) is _t or isinstance(v, _t)
        return None

    args = get_args(expected_type)
    if origin is list:
        elem_type = args[0]
        if elem_type is object:
            return lambda v: isinstance(v, list)
        if elem_type is int:
            def _check_list_int(v):
                if not isinstance(v, list):
                    return False
                for elem in v:
                    if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                        return False
                return True
            return _check_list_int
        if type(elem_type) is type and elem_type is not _NONE_TYPE:
            def _check_list_plain(v, _t=elem_type):
                if not isinstance(v, list):
                    return False
                for elem in v:
                    if type(elem) is not _t and not isinstance(elem, _t):
                        return False
                return True
            return _check_list_plain
        elem_check = _compile_validator(elem_type)
        if elem_check is None:
            return None
        def _check_list(v, _chk=elem_check):
            if not isinstance(v, list):
                return False
            for elem in v:
                if not _chk(elem):
                    return False
            return True
        return _check_list

    if origin is dict:
        key_type, val_type = args
        key_check = None if key_type is object else _compile_validator(key_type)
        val_check = None if val_type is object else _compile_validator(val_type)
        if (key_type is not object and key_check is None) or (val_type is not object and val_check is None):
            return None
        if key_check is None and val_check is None:
            return lambda v: isinstance(v, dict)
        if key_check is None:
            def _check_dict_v(v, _vchk=val_check):
                if not isinstance(v, dict):
                    return False
                for val in v.values():
                    if not _vchk(val):
                        return False
                return True
            return _check_dict_v
        if val_check is None:
            def _check_dict_k(v, _kchk=key_check):
                if not isinstance(v, dict):
                    return False
                for k in v:
                    if not _kchk(k):
                        return False
                return True
            return _check_dict_k
        def _check_dict(v, _kchk=key_check, _vchk=val_check):
            if not isinstance(v, dict):
                return False
            for k, val in v.items():
                if not _kchk(k) or not _vchk(val):
                    return False
            return True
        return _check_dict

    if origin is tuple:
        if not args:
            return lambda v: isinstance(v, tuple) and not v
        if len(args) == 2 and args[1] is Ellipsis:
            elem_type = args[0]
            if elem_type is object:
                return lambda v: isinstance(v, tuple)
            if elem_type is int:
                def _check_tuple_var_int(v):
                    if not isinstance(v, tuple):
                        return False
                    for elem in v:
                        if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                            return False
                    return True
                return _check_tuple_var_int
            elem_check = _compile_validator(elem_type)
            if elem_check is None:
                return None
            def _check_tuple_var(v, _chk=elem_check):
                if not isinstance(v, tuple):
                    return False
                for elem in v:
                    if not _chk(elem):
                        return False
                return True
            return _check_tuple_var
        checkers = tuple(_compile_validator(a) for a in args)
        if any(c is None for c in checkers):
            return None
        expected_len = len(checkers)
        if expected_len == 2:
            c0, c1 = checkers
            return lambda v, _c0=c0, _c1=c1: isinstance(v, tuple) and len(v) == 2 and _c0(v[0]) and _c1(v[1])
        if expected_len == 3:
            c0, c1, c2 = checkers
            return (
                lambda v, _c0=c0, _c1=c1, _c2=c2:
                isinstance(v, tuple) and len(v) == 3 and _c0(v[0]) and _c1(v[1]) and _c2(v[2])
            )
        def _check_tuple_fixed(v, _len=expected_len, _chks=checkers):
            if not isinstance(v, tuple) or len(v) != _len:
                return False
            for elem, chk in zip(v, _chks):
                if not chk(elem):
                    return False
            return True
        return _check_tuple_fixed

    if origin is set or origin is frozenset:
        elem_type = args[0]
        if elem_type is object:
            return lambda v, _o=origin: isinstance(v, _o)
        if elem_type is int:
            def _check_set_int(v, _o=origin):
                if not isinstance(v, _o):
                    return False
                for elem in v:
                    if type(elem) is not int and (isinstance(elem, bool) or not isinstance(elem, int)):
                        return False
                return True
            return _check_set_int
        if type(elem_type) is type and elem_type is not _NONE_TYPE:
            def _check_set_plain(v, _o=origin, _t=elem_type):
                if not isinstance(v, _o):
                    return False
                for elem in v:
                    if type(elem) is not _t and not isinstance(elem, _t):
                        return False
                return True
            return _check_set_plain
        elem_check = _compile_validator(elem_type)
        if elem_check is None:
            return None
        def _check_set(v, _o=origin, _chk=elem_check):
            if not isinstance(v, _o):
                return False
            for elem in v:
                if not _chk(elem):
                    return False
            return True
        return _check_set

    return None


def find_type_mismatch(value, expected_type, strict=False):
    """Return ``None`` if ``value`` conforms to ``expected_type``, else a pinpointed error string.

    Uses a fast-path for plain types and cached compiled predicates for parameterized types
    with zero string or path allocations on the valid path.
    For parameterized types, element checking is always strict (e.g. ``bool`` is rejected for ``int``).
    """
    if expected_type is object:
        return None
    if type(expected_type) is type:
        if expected_type is _NONE_TYPE:
            return None if value is None else f"expected NoneType, got {type(value).__name__}"
        if strict and expected_type is int and isinstance(value, bool):
            return f"expected int, got bool (value: {value!r})"
        if isinstance(value, expected_type):
            return None
        return f"expected {format_type_name(expected_type)}, got {type(value).__name__}"
    try:
        validator = _compile_validator(expected_type)
    except TypeError:
        validator = None
    if validator is not None and validator(value):
        return None
    return _find_mismatch_recursive(value, expected_type, (), strict)


def is_value_of_type(value, expected_type, strict=False):
    """Return True if ``value`` conforms to ``expected_type``."""
    return find_type_mismatch(value, expected_type, strict=strict) is None


def _plain_type_inherits(inheriting_type, base_type):
    if inheriting_type == base_type:
        return True
    if len(inheriting_type.__bases__) != 1:
        return False
    return _plain_type_inherits(inheriting_type.__bases__[0], base_type)


def _is_element_type_compatible(source_type, target_type):
    if source_type is bool and target_type is int:
        return False
    return is_type_compatible(source_type, target_type)


def is_type_compatible(source_type, target_type):
    """Check directional compatibility from ``source_type`` to ``target_type``.

    Narrowing (e.g. ``list`` -> ``list[int]`` or ``tuple[float, ...]`` -> ``tuple[float, float]``)
    is rejected; widening (e.g. ``list[int]`` -> ``list`` or ``tuple[float, float]`` ->
    ``tuple[float, ...]``) is allowed.
    """
    if source_type == target_type:
        return True
    if target_type is object:
        return True

    src_origin = get_origin(source_type)
    tgt_origin = get_origin(target_type)

    if src_origin is None and tgt_origin is None:
        assert isinstance(source_type, type) or isclass(source_type)
        assert isinstance(target_type, type) or isclass(target_type)
        return _plain_type_inherits(source_type, target_type)

    if src_origin is None and tgt_origin is not None:
        # Plain container (e.g. list) cannot satisfy a parameterized target (e.g. list[int]).
        return False

    if src_origin is not None and tgt_origin is None:
        return _plain_type_inherits(src_origin, target_type)

    # Both source and target are parameterized generics.
    if src_origin is not tgt_origin:
        return False

    src_args = get_args(source_type)
    tgt_args = get_args(target_type)

    if src_origin is tuple:
        if not tgt_args:
            return not src_args
        tgt_is_variadic = len(tgt_args) == 2 and tgt_args[1] is Ellipsis
        src_is_variadic = len(src_args) == 2 and src_args[1] is Ellipsis
        if tgt_is_variadic:
            if not src_args:
                return True
            if src_is_variadic:
                return _is_element_type_compatible(src_args[0], tgt_args[0])
            return all(_is_element_type_compatible(sa, tgt_args[0]) for sa in src_args)
        if src_is_variadic:
            return False
        return len(src_args) == len(tgt_args) and all(
            _is_element_type_compatible(sa, ta) for sa, ta in zip(src_args, tgt_args)
        )

    return len(src_args) == len(tgt_args) and all(
        _is_element_type_compatible(sa, ta) for sa, ta in zip(src_args, tgt_args)
    )


def _safe_eval_value(node, depth=0):
    """Safely evaluate a literal AST node plus ``set(...)`` and ``frozenset(...)`` calls."""
    if depth > _MAX_TYPE_DEPTH:
        raise ValueError(f"Value expression exceeds maximum nesting depth of {_MAX_TYPE_DEPTH}.")
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
        operand = _safe_eval_value(node.operand, depth + 1)
        if type(operand) in (int, float, complex):
            return +operand if isinstance(node.op, ast.UAdd) else -operand
        raise ValueError(f"Unsupported unary operand: {operand!r}")
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.Sub)):
        left = _safe_eval_value(node.left, depth + 1)
        right = _safe_eval_value(node.right, depth + 1)
        if type(left) in (int, float) and type(right) is complex:
            return left + right if isinstance(node.op, ast.Add) else left - right
        raise ValueError("Unsupported binary operation in literal value.")
    if isinstance(node, ast.List):
        return [_safe_eval_value(elt, depth + 1) for elt in node.elts]
    if isinstance(node, ast.Tuple):
        return tuple(_safe_eval_value(elt, depth + 1) for elt in node.elts)
    if isinstance(node, ast.Set):
        return {_safe_eval_value(elt, depth + 1) for elt in node.elts}
    if isinstance(node, ast.Dict):
        result = {}
        for k_node, v_node in zip(node.keys, node.values):
            if k_node is None:
                raise ValueError("Dictionary unpacking is not allowed in literal value.")
            result[_safe_eval_value(k_node, depth + 1)] = _safe_eval_value(v_node, depth + 1)
        return result
    if isinstance(node, ast.Call):
        if isinstance(node.func, ast.Name) and node.func.id in ('set', 'frozenset') and not node.keywords:
            constructor = set if node.func.id == 'set' else frozenset
            if not node.args:
                return constructor()
            if len(node.args) == 1:
                inner = _safe_eval_value(node.args[0], depth + 1)
                if not isinstance(inner, (list, tuple, set, frozenset)):
                    raise ValueError(f"Invalid {node.func.id} literal argument: {inner!r}")
                return constructor(inner)
        raise ValueError("Unsupported call in literal value.")
    raise ValueError(f"Unsupported syntax in literal value: {type(node).__name__}")


def convert_string_to_generic_value(string_value, data_type):
    """Safely parse a string literal and strictly validate it against a parameterized ``data_type``."""
    try:
        tree = ast.parse(string_value.strip(), mode='eval')
        converted = _safe_eval_value(tree.body)
    except (ValueError, SyntaxError, TypeError) as exc:
        raise AttributeError(
            f"Can't convert '{string_value}' to type '{format_type_name(data_type)}': {exc}"
        ) from exc

    mismatch = find_type_mismatch(converted, data_type, strict=True)
    if mismatch is not None:
        raise AttributeError(
            f"Can't convert '{string_value}' to type '{format_type_name(data_type)}': {mismatch}"
        )
    return converted

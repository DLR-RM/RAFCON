# Copyright (C) 2014-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Code creation and review were performed with the assistance of generative AI.

import builtins
import time
import typing

import pytest

from rafcon.utils import generic_types
from rafcon.utils import type_helpers

SAFE_TEST_ALLOWED_TYPES = {
    'builtins.int': builtins.int,
    'builtins.str': builtins.str,
    'builtins.float': builtins.float,
    'builtins.bool': builtins.bool,
    'builtins.list': builtins.list,
    'builtins.dict': builtins.dict,
    'builtins.tuple': builtins.tuple,
    'builtins.set': builtins.set,
    'builtins.frozenset': builtins.frozenset,
    'builtins.bytes': builtins.bytes,
    'builtins.range': builtins.range,
    'builtins.complex': builtins.complex,
    'builtins.bytearray': builtins.bytearray,
    'builtins.object': builtins.object,
    'builtins.NoneType': type(None),
    '__builtin__.int': builtins.int,
    '__builtin__.str': builtins.str,
    '__builtin__.list': builtins.list,
    '__builtin__.dict': builtins.dict,
    '__builtin__.tuple': builtins.tuple,
}


class _BaseSample:
    pass


class _SubSample(_BaseSample):
    pass


class _CustomSample:
    pass


class _OuterContainer:
    class Inner:
        pass


CUSTOM_QUALNAME = f"{_CustomSample.__module__}.{_CustomSample.__qualname__}"
NESTED_QUALNAME = f"{_OuterContainer.Inner.__module__}.{_OuterContainer.Inner.__qualname__}"


@pytest.mark.parametrize("expr, expected, canonical", [
    ("list[str]", list[str], "list[str]"),
    (" list[ str ] ", list[str], "list[str]"),
    ("dict[int, str]", dict[int, str], "dict[int, str]"),
    ("dict[ str ,  list[ int ] ]", dict[str, list[int]], "dict[str, list[int]]"),
    ("set[int]", set[int], "set[int]"),
    ("frozenset[str]", frozenset[str], "frozenset[str]"),
    ("tuple[float, float, float]", tuple[float, float, float], "tuple[float, float, float]"),
    ("tuple[float, ...]", tuple[float, ...], "tuple[float, ...]"),
    ("tuple[()]", tuple[()], "tuple[()]"),
    ("list[None]", list[type(None)], "list[NoneType]"),
    ("list[NoneType]", list[type(None)], "list[NoneType]"),
    ("builtins.list[builtins.str]", list[str], "list[str]"),
    ("__builtin__.dict[__builtin__.int, __builtin__.str]", dict[int, str], "dict[int, str]"),
    ("typing.List[str]", list[str], "list[str]"),
    ("typing.Dict[int, str]", dict[int, str], "dict[int, str]"),
    ("typing.Tuple[float, ...]", tuple[float, ...], "tuple[float, ...]"),
    ("typing.Set[int]", set[int], "set[int]"),
    ("typing.FrozenSet[str]", frozenset[str], "frozenset[str]"),
])
def test_parse_and_format_canonical_types(expr, expected, canonical):
    parsed = type_helpers.convert_string_to_type(
        expr, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
    )
    assert parsed == expected
    assert generic_types.format_type_name(parsed) == canonical
    assert generic_types.serialize_data_type(parsed) == canonical


def test_plain_types_and_typing_special_aliases():
    assert generic_types.serialize_data_type(int) is int
    assert generic_types.serialize_data_type(list) is list
    assert generic_types.format_type_name(int) == "int"
    assert generic_types.format_type_name(type(None)) == "NoneType"
    assert generic_types.format_type_name(_CustomSample) == CUSTOM_QUALNAME
    assert not generic_types.is_parameterized_type(list)
    assert not generic_types.is_parameterized_type(typing.List)
    assert generic_types.is_parameterized_type(list[int])
    assert generic_types.is_parameterized_type(tuple[()])

    assert type_helpers.convert_string_to_type(
        typing.List[str], allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
    ) == list[str]
    assert type_helpers.convert_string_to_type(
        typing.Tuple[float, ...], allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
    ) == tuple[float, ...]
    assert type_helpers.convert_string_to_type(
        typing.List, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
    ) is list
    assert type_helpers.convert_string_to_type(
        typing.Tuple, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
    ) is tuple


@pytest.mark.parametrize("bad_expr", [
    "",
    "   ",
    "list[",
    "list[]",
    "list[int, str]",
    "dict[str]",
    "dict[str, int, float]",
    "set[int, str]",
    "frozenset[int, str]",
    "int[str]",
    "object[int]",
    "list[...]",
    "dict[str, ...]",
    "tuple[...]",
    "tuple[int, float, ...]",
    "tuple[..., int]",
    "list[123]",
    "list['str']",
    "list[int]()",
    "__import__('os').system('echo x')",
    "list[int] | str",
    "list[" * 40 + "int" + "]" * 40,
])
def test_invalid_or_unsafe_type_expressions_rejected(bad_expr):
    with pytest.raises(ValueError):
        generic_types.parse_generic_type(
            bad_expr, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
        )


def test_allowlist_and_untrusted_types_gating():
    expr = f"list[{CUSTOM_QUALNAME}]"

    # Disallowed when not in allowlist and ALLOW_UNTRUSTED_DATA_TYPES is False.
    with pytest.raises(ValueError, match="ALLOW_UNTRUSTED_DATA_TYPES"):
        type_helpers.convert_string_to_type(
            expr, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
        )

    # Allowed when allow_untrusted_types is True.
    parsed_untrusted = type_helpers.convert_string_to_type(
        expr, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=True
    )
    assert parsed_untrusted == list[_CustomSample]
    assert generic_types.format_type_name(parsed_untrusted) == expr

    # Must still be rejected when toggled back to False (no stale cache bypass).
    with pytest.raises(ValueError, match="ALLOW_UNTRUSTED_DATA_TYPES"):
        type_helpers.convert_string_to_type(
            expr, allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
        )

    # Allowed when included in an extended/startup allowlist even with untrusted disabled.
    extended_allowlist = dict(SAFE_TEST_ALLOWED_TYPES)
    extended_allowlist[CUSTOM_QUALNAME] = _CustomSample
    parsed_allowed = type_helpers.convert_string_to_type(
        expr, allowed_types=extended_allowlist, allow_untrusted_types=False
    )
    assert parsed_allowed == list[_CustomSample]

    # Direct Python GenericAlias obeys the exact same allowlist rule.
    with pytest.raises(ValueError, match="ALLOW_UNTRUSTED_DATA_TYPES"):
        type_helpers.convert_string_to_type(
            list[_CustomSample], allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=False
        )
    assert type_helpers.convert_string_to_type(
        list[_CustomSample], allowed_types=extended_allowlist, allow_untrusted_types=False
    ) == list[_CustomSample]
    assert type_helpers.convert_string_to_type(
        list[_CustomSample], allowed_types=SAFE_TEST_ALLOWED_TYPES, allow_untrusted_types=True
    ) == list[_CustomSample]


@pytest.mark.parametrize("expected_type, value", [
    (list[str], []),
    (list[str], ["a", "b"]),
    (dict[int, str], {1: "one", 2: "two"}),
    (dict[str, list[int]], {"nums": [1, 2, 3]}),
    (set[int], {1, 2}),
    (frozenset[str], frozenset({"x", "y"})),
    (tuple[float, float, float], (1.0, 2.0, 3.0)),
    (tuple[float, ...], ()),
    (tuple[float, ...], (1.0, 2.0, 3.0, 4.0)),
    (tuple[()], ()),
    (list[type(None)], [None, None]),
    (list[_CustomSample], [_CustomSample()]),
    (int, True),  # Plain non-generic int preserves existing RAFCON isinstance behavior.
])
def test_validate_valid_values(expected_type, value):
    assert generic_types.find_type_mismatch(value, expected_type) is None
    assert generic_types.is_value_of_type(value, expected_type)


@pytest.mark.parametrize("expected_type, value, expected_snippet", [
    (list[str], ("a", "b"), "expected list[str], got tuple"),
    (list[str], ["a", 42], "at [1]: expected str, got int"),
    (list[int], [True, 1], "at [0]: expected int, got bool"),
    (list[float], [1.0, 2], "at [1]: expected float, got int"),
    (list[str], ["a", None], "at [1]: expected str, got NoneType"),
    (dict[int, str], {"bad": "val"}, "at [key 'bad']: expected int, got str"),
    (dict[int, str], {True: "val"}, "at [key True]: expected int, got bool"),
    (dict[str, list[int]], {"items": [1, 2, "oops"]}, "at ['items'][2]: expected int, got str"),
    (tuple[float, float, float], (1.0, 2.0), "length 3"),
    (tuple[float, float, float], (1.0, 2, 3.0), "at [1]: expected float, got int"),
    (tuple[float, ...], (1.0, "bad"), "at [1]: expected float, got str"),
    (tuple[()], (1,), "length 0"),
    (set[int], {1, "two"}, "expected int, got str"),
    (frozenset[int], {1, 2}, "expected frozenset[int], got set"),
    (list[type(None)], [None, 1], "at [1]: expected NoneType, got int"),
    (int, True, "expected int, got bool"),  # When strict=True is explicitly requested.
])
def test_validate_invalid_values_pinpointed_errors(expected_type, value, expected_snippet):
    strict = expected_type is int
    mismatch = generic_types.find_type_mismatch(value, expected_type, strict=strict)
    assert mismatch is not None
    assert expected_snippet in mismatch


@pytest.mark.parametrize("source_type, target_type, expected", [
    (list[int], list[int], True),
    (list[int], list, True),
    (list[int], object, True),
    (list, list[int], False),
    (object, list[int], False),
    (list[int], list[str], False),
    (list[bool], list[int], False),
    (list[bool], list[object], True),
    (list[_SubSample], list[_BaseSample], True),
    (list[_BaseSample], list[_SubSample], False),
    (dict[str, list[int]], dict[str, list], True),
    (dict[str, list], dict[str, list[int]], False),
    (dict[str, int], dict, True),
    (dict, dict[str, int], False),
    (tuple[float, float, float], tuple[float, float, float], True),
    (tuple[float, float, float], tuple[float, ...], True),
    (tuple[float, float, float], tuple, True),
    (tuple[float, ...], tuple[float, float, float], False),
    (tuple[float, float], tuple[float, float, float], False),
    (tuple, tuple[float, float, float], False),
    (tuple[()], tuple[()], True),
    (tuple[()], tuple[float, ...], True),
    (tuple[()], tuple, True),
    (tuple[()], tuple[float], False),
    (set[int], set, True),
    (set, set[int], False),
    (set[int], frozenset[int], False),
    (_SubSample, _BaseSample, True),
    (_BaseSample, _SubSample, False),
    (int, object, True),
])
def test_directional_type_compatibility(source_type, target_type, expected):
    assert type_helpers.type_inherits_of_type(source_type, target_type) is expected


@pytest.mark.parametrize("string_val, data_type, expected", [
    ("['a', 'b']", list[str], ["a", "b"]),
    ("{1: 'a', 2: 'b'}", dict[int, str], {1: "a", 2: "b"}),
    ("(1.0, 2.0, 3.0)", tuple[float, float, float], (1.0, 2.0, 3.0)),
    ("(1.0, 2.0)", tuple[float, ...], (1.0, 2.0)),
    ("()", tuple[()], ()),
    ("{1, 2}", set[int], {1, 2}),
    ("set()", set[int], set()),
    ("frozenset()", frozenset[str], frozenset()),
    ("frozenset(['a', 'b'])", frozenset[str], frozenset({"a", "b"})),
    ("[frozenset({1, 2}), frozenset()]", list[frozenset[int]], [frozenset({1, 2}), frozenset()]),
    (
        "{'k': (set(), frozenset(['a', 'b']))}",
        dict[str, tuple[set[int], frozenset[str]]],
        {"k": (set(), frozenset({"a", "b"}))},
    ),
    (
        "{frozenset({1, 2}), frozenset({3})}",
        set[frozenset[int]],
        {frozenset({1, 2}), frozenset({3})},
    ),
    ("frozenset({(1, -2), (3, +4)})", frozenset[tuple[int, int]], frozenset({(1, -2), (3, 4)})),
    (
        "{frozenset({1, 2}): 'ok'}",
        dict[frozenset[int], str],
        {frozenset({1, 2}): "ok"},
    ),
    ("$my_gvm_key", list[int], "$my_gvm_key"),
])
def test_convert_string_value_to_generic_value_valid(string_val, data_type, expected):
    assert type_helpers.convert_string_value_to_type_value(string_val, data_type) == expected


@pytest.mark.parametrize("string_val, data_type", [
    ("[1, 'x']", list[int]),
    ("[True, 1]", list[int]),
    ("(1.0, 2.0)", tuple[float, float, float]),
    ("(1.0, 2, 3.0)", tuple[float, float, float]),
    ("{'a': 1}", dict[str, float]),
    ("{1, 2}", frozenset[int]),
    ("frozenset(123)", frozenset[int]),
    ("frozenset('abc')", frozenset[str]),
    ("[frozenset(123)]", list[frozenset[int]]),
    ("[frozenset({1, 'bad'})]", list[frozenset[int]]),
    ("[frozenset(iterable=[1, 2])]", list[frozenset[int]]),
    ("[frozenset([1], [2])]", list[frozenset[int]]),
    ("[eval('1')]", list[int]),
    ("[__import__('os').getpid()]", list[int]),
    ("[-True]", list[int]),
    ("{**{1: 'a'}}", dict[int, str]),
    ("not_a_literal", list[str]),
    ("None", list[str]),
])
def test_convert_string_value_to_generic_value_invalid(string_val, data_type):
    with pytest.raises(AttributeError):
        type_helpers.convert_string_value_to_type_value(string_val, data_type)


def test_nested_class_qualname_format_and_round_trip():
    formatted = generic_types.format_type_name(list[_OuterContainer.Inner])
    assert formatted == f"list[{NESTED_QUALNAME}]"
    assert "._OuterContainer.Inner" in formatted

    # Rejected when not allowlisted and allow_untrusted_types is False.
    with pytest.raises(ValueError, match="not in the allowed data types list"):
        generic_types.parse_generic_type(
            formatted,
            allowed_types=SAFE_TEST_ALLOWED_TYPES,
            allow_untrusted_types=False,
        )

    # Resolved cleanly when allowlisted under module.__qualname__.
    allowed_with_nested = {**SAFE_TEST_ALLOWED_TYPES, NESTED_QUALNAME: _OuterContainer.Inner}
    parsed_allowed = generic_types.parse_generic_type(
        formatted,
        allowed_types=allowed_with_nested,
        allow_untrusted_types=False,
    )
    assert parsed_allowed == list[_OuterContainer.Inner]

    # Resolved cleanly via untrusted lookup.
    parsed_untrusted = generic_types.parse_generic_type(
        formatted,
        allowed_types=SAFE_TEST_ALLOWED_TYPES,
        allow_untrusted_types=True,
    )
    assert parsed_untrusted == list[_OuterContainer.Inner]


def test_parse_cache_and_validation_performance():
    generic_types._parse_type_ast.cache_clear()
    for _ in range(10):
        generic_types.parse_generic_type(
            "dict[str, list[tuple[float, float, float]]]",
            allowed_types=SAFE_TEST_ALLOWED_TYPES,
            allow_untrusted_types=False,
        )
    info = generic_types._parse_type_ast.cache_info()
    assert info.misses == 1
    assert info.hits == 9

    large_list = list(range(100000))
    start = time.perf_counter()
    assert generic_types.find_type_mismatch(large_list, list[int]) is None
    elapsed = time.perf_counter() - start
    assert elapsed < 0.2


def test_real_jsonconversion_round_trip_and_allowlist(tmp_path):
    from rafcon.core.config import global_config
    from rafcon.core.state_elements.data_port import InputDataPort, OutputDataPort
    from rafcon.core.state_elements.scope import ScopedData, ScopedVariable
    from rafcon.utils import storage_utils

    prev_untrusted = global_config.get_config_value("ALLOW_UNTRUSTED_DATA_TYPES", False)
    prev_checks = global_config.get_config_value("LOAD_SM_WITH_CHECKS", True)
    try:
        global_config.set_config_value("ALLOW_UNTRUSTED_DATA_TYPES", False)
        global_config.set_config_value("LOAD_SM_WITH_CHECKS", True)

        round_trip_cases = [
            ("list_str", "list[str]", ["a", "b"]),
            ("list_none", "list[NoneType]", [None, None]),
            ("dict_str_int", "dict[str, int]", {"a": 1, "1": 42}),
            ("dict_int_str", "dict[int, str]", {1: "one", 2: "two"}),
            ("dict_float_str", "dict[float, str]", {1.5: "x", 2.0: "y"}),
            ("dict_bool_str", "dict[bool, str]", {True: "yes", False: "no"}),
            ("dict_nested", "dict[str, dict[float, list[int]]]", {"k": {1.5: [1, 2]}}),
            ("dict_str_tuple", "dict[str, tuple[float, float, float]]", {"p": (1.0, 2.0, 3.0)}),
            ("dict_tuple_str", "dict[tuple[int, int], str]", {(1, 2): "origin", (3, 4): "end"}),
            ("dict_frozenset_str", "dict[frozenset[int], str]", {frozenset({1, 2}): "pair"}),
            ("dict_none_str", "dict[NoneType, str]", {None: "empty"}),
            ("dict_mixed_collision", "dict[object, str]", {1: "int_key", "1": "str_key"}),
            ("tuple_fixed", "tuple[float, float, float]", (1.0, 2.0, 3.0)),
            ("tuple_var", "tuple[float, ...]", (1.0, 2.0)),
            ("tuple_empty", "tuple[()]", ()),
            ("set_int", "set[int]", {1, 2}),
            ("frozenset_str", "frozenset[str]", frozenset({"a", "b"})),
            ("frozenset_tuple", "frozenset[tuple[int, int]]", frozenset({(1, 2), (3, 4)})),
        ]

        for idx, (name, dtype, default_val) in enumerate(round_trip_cases, 1):
            path = str(tmp_path / f"{name}.json")
            port = InputDataPort(name, dtype, default_val, data_port_id=idx)
            storage_utils.write_dict_to_json(port, path)
            loaded = storage_utils.load_objects_from_json(path)
            assert loaded.data_type == port.data_type, name
            assert loaded.default_value == default_val, f"{name}: {loaded.default_value!r} != {default_val!r}"
            if isinstance(default_val, dict):
                assert [(type(k), k) for k in loaded.default_value] == [(type(k), k) for k in default_val], name
            assert generic_types.is_value_of_type(loaded.default_value, loaded.data_type), name

        # Also verify plain type stays a __type__ dict, ScopedVariable, and unsafe_init round-trips.
        bundle_path = str(tmp_path / "bundle.json")
        plain_port = OutputDataPort("plain_out", list, [1, "x"], data_port_id=50)
        sv = ScopedVariable("sv_fs", "frozenset[str]", "frozenset(['alpha'])", scoped_variable_id=51)
        storage_utils.write_dict_to_json({"plain": plain_port, "sv": sv}, bundle_path)

        import json
        raw = json.loads((tmp_path / "bundle.json").read_text())
        assert raw["plain"]["data_type"] == {"__type__": "__builtin__.list"}
        assert raw["sv"]["data_type"] == "frozenset[str]"

        for checks in (True, False):
            global_config.set_config_value("LOAD_SM_WITH_CHECKS", checks)
            loaded_bundle = storage_utils.load_objects_from_json(bundle_path)
            assert loaded_bundle["plain"].data_type is list
            assert loaded_bundle["sv"].data_type == frozenset[str]
            assert loaded_bundle["sv"].default_value == frozenset({"alpha"})

        # ScopedData round-trips via state_element_to_dict / from_dict.
        sd = ScopedData("sd_d", {"1": 10}, "dict[str, int]", "STATEA", ScopedVariable)
        sd_dict = ScopedData.state_element_to_dict(sd)
        assert sd_dict["value_type"] == "dict[str, int]"
        for checks in (True, False):
            global_config.set_config_value("LOAD_SM_WITH_CHECKS", checks)
            sd_loaded = ScopedData.from_dict(sd_dict)
            assert sd_loaded.value_type == dict[str, int]
            assert sd_loaded.value == {"1": 10}

        # Untrusted custom class inside generic must be rejected on load when disabled, allowed when enabled.
        evil_path = str(tmp_path / "evil.json")
        (tmp_path / "evil.json").write_text(json.dumps({
            "__jsonqualname__": "rafcon.core.state_elements.data_port.InputDataPort",
            "data_port_id": 99,
            "name": "evil",
            "data_type": f"list[{CUSTOM_QUALNAME}]",
            "default_value": None,
        }))
        for checks in (True, False):
            global_config.set_config_value("LOAD_SM_WITH_CHECKS", checks)
            with pytest.raises(ValueError, match="ALLOW_UNTRUSTED_DATA_TYPES"):
                storage_utils.load_objects_from_json(evil_path)

        global_config.set_config_value("ALLOW_UNTRUSTED_DATA_TYPES", True)
        global_config.set_config_value("LOAD_SM_WITH_CHECKS", True)
        loaded_custom = storage_utils.load_objects_from_json(evil_path)
        assert loaded_custom.data_type == list[_CustomSample]

        # Invalid dict keys in JSON must still be rejected (no silent coercion of bad data).
        bad_float_path = str(tmp_path / "bad_float.json")
        (tmp_path / "bad_float.json").write_text(json.dumps({
            "__jsonqualname__": "rafcon.core.state_elements.scope.ScopedVariable",
            "data_port_id": 100,
            "name": "bad_float",
            "data_type": "dict[float, str]",
            "default_value": {"not_a_float": "x"},
        }))
        global_config.set_config_value("ALLOW_UNTRUSTED_DATA_TYPES", False)
        with pytest.raises(TypeError, match="expected float, got str"):
            storage_utils.load_objects_from_json(bad_float_path)
    finally:
        global_config.set_config_value("ALLOW_UNTRUSTED_DATA_TYPES", prev_untrusted)
        global_config.set_config_value("LOAD_SM_WITH_CHECKS", prev_checks)


def test_state_machine_save_load_and_directional_data_flows(tmp_path):
    from rafcon.core.state_machine import StateMachine
    from rafcon.core.states.execution_state import ExecutionState
    from rafcon.core.states.hierarchy_state import HierarchyState
    from rafcon.core.storage import storage

    root = HierarchyState("Root", state_id="ROOT")
    prod = ExecutionState("Producer", state_id="PROD")
    cons_strict = ExecutionState("ConsumerStrict", state_id="CONSS")
    cons_plain = ExecutionState("ConsumerPlain", state_id="CONSP")

    p_out_list_int = prod.add_output_data_port("nums", "list[int]")
    p_out_raw_list = prod.add_output_data_port("raw_list", list)
    p_in_list_int = cons_strict.add_input_data_port("nums", "list[int]")
    p_in_plain_list = cons_plain.add_input_data_port("nums", list)
    sv_pose = root.add_scoped_variable("pose", "tuple[float, float, float]", (1.0, 2.0, 3.0))
    sv_frozen = root.add_scoped_variable("tags", "frozenset[str]", frozenset({"init"}))

    root.add_state(prod)
    root.add_state(cons_strict)
    root.add_state(cons_plain)

    # Widening allowed; narrowing rejected with clear message.
    root.add_data_flow("PROD", p_out_list_int, "CONSP", p_in_plain_list)
    root.add_data_flow("PROD", p_out_list_int, "CONSS", p_in_list_int)
    with pytest.raises(ValueError, match=r"from 'list' to 'list\[int\]'"):
        root.add_data_flow("PROD", p_out_raw_list, "CONSS", p_in_list_int)

    sm = StateMachine(root)
    sm_path = str(tmp_path / "generic_sm")
    storage.save_state_machine_to_path(sm, sm_path)
    loaded_sm = storage.load_state_machine_from_path(sm_path)

    loaded_root = loaded_sm.root_state
    assert loaded_root.scoped_variables[sv_pose].data_type == tuple[float, float, float]
    assert loaded_root.scoped_variables[sv_pose].default_value == (1.0, 2.0, 3.0)
    assert loaded_root.scoped_variables[sv_frozen].data_type == frozenset[str]
    assert loaded_root.scoped_variables[sv_frozen].default_value == frozenset({"init"})
    assert loaded_root.states["PROD"].output_data_ports[p_out_list_int].data_type == list[int]
    assert loaded_root.states["CONSP"].input_data_ports[p_in_plain_list].data_type is list


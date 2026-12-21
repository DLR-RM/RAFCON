# Copyright (C) 2014-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Code creation was performed with generative AI.

import copy
import os

from rafcon.core.config import global_config
from rafcon.core.singleton import library_manager
from rafcon.core.state_machine import StateMachine
from rafcon.core.states.execution_state import ExecutionState
from rafcon.core.states.hierarchy_state import HierarchyState
from rafcon.core.states.library_state import LibraryState
from rafcon.core.storage import storage
# needed for yaml parsing
from rafcon.core.states.preemptive_concurrency_state import PreemptiveConcurrencyState
from rafcon.core.states.barrier_concurrency_state import BarrierConcurrencyState
from rafcon.gui.utils.outdated_libraries import find_outdated_library_states


def _save_library(root_dir, name, root_state):
    storage.save_state_machine_to_path(StateMachine(root_state), os.path.join(root_dir, name))


def _make_hierarchy(name, *children):
    state = HierarchyState(name)
    for child in children:
        state.add_state(child)
    return state


def test_outdated_library_detection(tmp_path):
    root_dir = str(tmp_path)
    global_config.set_config_value("LIBRARY_PATHS", {"tmplibs": root_dir})

    # library B, and library A that uses B
    _save_library(root_dir, "libB", _make_hierarchy("B v1"))
    library_manager.initialize()
    lib_b_in_a = LibraryState("tmplibs", "libB", "0.1", name="B in A")
    _save_library(root_dir, "libA", _make_hierarchy("A v1", lib_b_in_a))
    library_manager.initialize()

    # state machine under test: root with library A, a library B and a plain execution state
    lib_a = LibraryState("tmplibs", "libA", "0.1", name="A")
    lib_b = LibraryState("tmplibs", "libB", "0.1", name="B")
    plain = ExecutionState("plain")
    root = _make_hierarchy("root", lib_a, lib_b, plain)

    assert find_outdated_library_states(root) == []
    assert not lib_a.is_outdated and not lib_b.is_outdated

    # saving library B makes every instance of B outdated, including the one nested in A
    _save_library(root_dir, "libB", _make_hierarchy("B v2"))
    outdated = find_outdated_library_states(root)
    nested_b = lib_a.state_copy.states[next(iter(lib_a.state_copy.states))]
    assert lib_b in outdated and nested_b in outdated and len(outdated) == 2
    assert not lib_a.is_outdated

    # only the selected state and what encloses it is checked
    assert find_outdated_library_states(plain) == []
    assert find_outdated_library_states(lib_b) == [lib_b]
    assert find_outdated_library_states(nested_b) == [nested_b]  # no outdated ancestor, A itself is up to date

    # new instances (and copies) must see the saved version, not the cached old one, and are not outdated
    new_b = LibraryState("tmplibs", "libB", "0.1", name="new B")
    assert new_b.state_copy.name == "B v2" and not new_b.is_outdated
    copied_b = copy.copy(lib_b)
    assert copied_b.state_copy.name == "B v2" and not copied_b.is_outdated
    assert lib_b.state_copy.name == "B v1" and lib_b.is_outdated  # the old instance stays flagged

    # saving library A makes A outdated, and a state inside A is run from an outdated enclosing library
    _save_library(root_dir, "libA", _make_hierarchy("A v2"))
    assert lib_a.is_outdated
    assert find_outdated_library_states(nested_b) == [lib_a, nested_b]

    # reloading (a fresh LibraryState, as a refresh creates it) clears the flag
    assert not LibraryState("tmplibs", "libA", "0.1", name="A reloaded").is_outdated


def test_confirm_start_despite_outdated_libraries(tmp_path, monkeypatch):
    import rafcon.gui.utils.outdated_libraries as ol
    from rafcon.core.singleton import state_machine_execution_engine
    from rafcon.gui.config import global_gui_config

    root_dir = str(tmp_path)
    global_config.set_config_value("LIBRARY_PATHS", {"tmplibs": root_dir})
    _save_library(root_dir, "libB", _make_hierarchy("B v1"))
    library_manager.initialize()

    current = {"root": _make_hierarchy("root", LibraryState("tmplibs", "libB", "0.1", name="B"))}
    get_state = lambda: current["root"]
    refreshed = []

    def refresh():  # like a real refresh: all states are replaced by freshly loaded ones
        refreshed.append(True)
        current["root"] = _make_hierarchy("root", LibraryState("tmplibs", "libB", "0.1", name="B"))

    def noop_refresh():  # a refresh the user cancelled
        refreshed.append(True)

    saved_config = {}
    monkeypatch.setattr(global_gui_config, "set_config_value", lambda k, v: saved_config.update({k: v}))
    monkeypatch.setattr(global_gui_config, "save_configuration", lambda: None)

    def ask(response, dont_ask_again=False):
        monkeypatch.setattr(ol, "_ask_user", lambda outdated: (response, dont_ask_again))

    # nothing outdated: no dialog at all
    monkeypatch.setattr(ol, "_ask_user", lambda outdated: 1 / 0)
    assert ol.confirm_start_despite_outdated_libraries(get_state, refresh)

    _save_library(root_dir, "libB", _make_hierarchy("B v2"))  # root is outdated now

    ask(ol.CANCEL)
    assert not ol.confirm_start_despite_outdated_libraries(get_state, refresh) and not refreshed

    ask(ol.START_ANYWAY, dont_ask_again=True)
    assert ol.confirm_start_despite_outdated_libraries(get_state, refresh) and not refreshed
    assert saved_config == {ol.CONFIG_KEY: False}

    ask(ol.REFRESH_AND_START)
    assert not ol.confirm_start_despite_outdated_libraries(get_state, noop_refresh)  # cancelled refresh aborts
    assert ol.confirm_start_despite_outdated_libraries(get_state, refresh)
    assert not find_outdated_library_states(current["root"])

    # a running execution is only resumed: no check
    _save_library(root_dir, "libB", _make_hierarchy("B v3"))
    monkeypatch.setattr(state_machine_execution_engine, "finished_or_stopped", lambda: False)
    monkeypatch.setattr(ol, "_ask_user", lambda outdated: 1 / 0)
    assert ol.confirm_start_despite_outdated_libraries(get_state, refresh)

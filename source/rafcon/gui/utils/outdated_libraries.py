# New file, suggested location: rafcon/gui/utils/outdated_libraries.py
# Copyright (C) 2015-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Contributors:
# Johannes Ernst <j.ernst@dlr.de>
# 
# Code creation was performed with generative AI.


"""Detection of outdated library states before a state machine is executed.

A LibraryState is "outdated" if the library it was loaded from has been saved
after the LibraryState was loaded (see LibraryManager.notify_state_machine_saved
and LibraryState.is_outdated). Reloading happens if the user explicitly chooses
it in the dialog.

The LibraryManager counts all state machine saves with a global counter, the tick, 
and remembers the tick of the last save for every state machine folder. A LibraryState
stores the current tick right before it loads its library from disk. It is outdated
if its library folder was saved at a later tick than the stored one, i.e. if the library
was saved after the library state was loaded. Checking is only a dictionary lookup per
library state and needs no disk access. A reload creates new library states with the
current tick, so the outdated flag clears itself. Saving a state machine also drops it
from the LibraryManager's cache of loaded libraries, so library states created afterwards
(e.g. by copy and paste) are loaded from disk and not from the old cached version.
"""

from collections import OrderedDict

from rafcon.core.states.container_state import ContainerState
from rafcon.core.states.library_state import LibraryState
from rafcon.core.states.state import State
from rafcon.utils import log

logger = log.get_logger(__name__)

CONFIG_KEY = "CHECK_OUTDATED_LIBRARIES_ON_START"

# Gtk response ids (custom ids have to be positive)
CANCEL = 1
START_ANYWAY = 2
REFRESH_AND_START = 3


def find_outdated_library_states(state):
    """Return all outdated LibraryState instances that are relevant for executing the given state.

    This is a pure in-memory walk without any disk access. It descends into the loaded state_copy of
    library states, so libraries used inside libraries are found as well.
    """
    outdated = []

    parent = state.parent
    while isinstance(parent, State):
        if isinstance(parent, LibraryState) and parent.is_outdated:
            outdated.append(parent)
        parent = parent.parent

    stack = [state]
    while stack:
        current_state = stack.pop()
        if isinstance(current_state, LibraryState):
            if current_state.is_outdated:
                outdated.append(current_state)
            if current_state.state_copy is not None:
                stack.append(current_state.state_copy)
        elif isinstance(current_state, ContainerState):
            stack.extend(current_state.states.values())
    return outdated


def _group_by_library(outdated_states):
    """Map 'library_path/library_name' -> number of outdated instances."""
    groups = OrderedDict()
    for state in outdated_states:
        key = "{}/{}".format(state.library_path, state.library_name)
        groups[key] = groups.get(key, 0) + 1
    return groups


def _get_main_window():
    try:
        from rafcon.gui.singleton import main_window_controller
        return main_window_controller.view.get_top_widget()
    except Exception:  # dialog still works without a parent window
        return None


def _ask_user(outdated_states):
    """Show the dialog. Returns (response, dont_ask_again)."""
    from gi.repository import Gtk
    from rafcon.gui.utils.dialog import RAFCONColumnCheckboxDialog

    groups = _group_by_library(outdated_states)
    lines = ["\u2022 {} ({}x)".format(name, count) if count > 1 else "\u2022 " + name
             for name, count in groups.items()]
    text = ("The following libraries were changed after this state machine was loaded. "
            "Starting now would execute the old versions:\n\n" + "\n".join(lines))

    dialog = RAFCONColumnCheckboxDialog(
        text, ["Cancel", "Start anyway", "Refresh and start"],
        checkbox_texts=["Don't check for outdated libraries again (applied after 'Start anyway')"],
        message_type=Gtk.MessageType.WARNING, parent=True)
    dialog.checkboxes[0].set_halign(Gtk.Align.CENTER)
    dialog.set_default_response(CANCEL)

    response = dialog.run()
    dont_ask_again = dialog.get_checkbox_state_by_index(0)
    dialog.destroy()
    return response, dont_ask_again


def confirm_start_despite_outdated_libraries(get_state_to_check, refresh_callback):
    """Check for outdated libraries before an execution is started.

    :param get_state_to_check: callable returning the state whose subtree has to be checked,
        e.g. the root state of the selected state machine, or the selected state if only that
        one is executed. It is a callable (not the state itself) because a refresh replaces
        all state objects, so the state has to be looked up again afterwards. It may return
        None if there is nothing to check.
    :param refresh_callback: callable that triggers the existing "refresh selected state machine" action.
    :return: True if the execution should continue, False if it should be aborted.
    """
    from rafcon.core.singleton import state_machine_execution_engine
    from rafcon.gui.config import global_gui_config

    if not global_gui_config.get_config_value(CONFIG_KEY, True):
        return True

    # While an execution is running or paused, "start" only resumes it, and refresh is not possible
    if not state_machine_execution_engine.finished_or_stopped():
        return True

    state = get_state_to_check()
    if state is None:
        return True
    outdated = find_outdated_library_states(state)
    if not outdated:
        return True

    response, dont_ask_again = _ask_user(outdated)

    if response == START_ANYWAY:
        if dont_ask_again:
            global_gui_config.set_config_value(CONFIG_KEY, False)
            global_gui_config.save_configuration()
            logger.info("Check for outdated libraries on start was disabled in the GUI config")
        return True

    if response == REFRESH_AND_START:
        refresh_callback()
        # The refresh can be aborted by the user (e.g. at the "unsaved changes" question).
        # In that case the state machine must not silently be started with the old library versions.
        state = get_state_to_check()
        if state is not None and find_outdated_library_states(state):
            logger.info("Start aborted: The state machine still contains outdated libraries")
            return False
        return True

    return False  # Cancel, or dialog closed

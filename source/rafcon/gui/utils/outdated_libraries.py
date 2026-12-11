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

# TODO:
#  - test state copy and loading from library manager, copies also tick?
#  - check what happens if start then refresh unsaved changes combined (multiple pop-ups work?)
#  - check for all start options whether correct state machine is checked
#  - append description below with tick concept explanation
#  - add unit tests

"""Detection of outdated library states before a state machine is executed.

A LibraryState is "outdated" if the library it was loaded from has been saved
after the LibraryState was loaded (see LibraryManager.notify_state_machine_saved
and LibraryState.is_outdated). Reloading happens if the user explicitly chooses
it in the dialog.
"""

from collections import OrderedDict

from rafcon.core.states.container_state import ContainerState
from rafcon.core.states.library_state import LibraryState
from rafcon.gui.config import global_gui_config
from rafcon.utils import log

logger = log.get_logger(__name__)

CONFIG_KEY = "CHECK_OUTDATED_LIBRARIES_ON_START"

# Gtk response ids (custom ids have to be positive)
CANCEL = 1
START_ANYWAY = 2
REFRESH_AND_START = 3


def find_outdated_library_states(root_state):
    """Return all LibraryState instances below root_state that are outdated.
    
    Also descends into the loaded state_copy of library states, so libraries used inside
    libraries are found.
    """
    outdated, stack = [], [root_state]
    while stack:
        state = stack.pop()
        if isinstance(state, LibraryState):
            if state.is_outdated:
                outdated.append(state)
            if state.state_copy is not None:
                stack.append(state.state_copy)
        elif isinstance(state, ContainerState):
            stack.extend(state.states.values())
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
    from gi.repository import Gtk  # imported here so the finder stays usable without GTK

    groups = _group_by_library(outdated_states)
    lines = ["{}  ({}x)".format(name, count) if count > 1 else name for name, count in groups.items()]

    dialog = Gtk.MessageDialog(_get_main_window(), Gtk.DialogFlags.MODAL, Gtk.MessageType.WARNING,
                               Gtk.ButtonsType.NONE, "This state machine uses outdated libraries")
    dialog.format_secondary_text(
        "The following libraries were changed after this state machine was loaded. "
        "Starting now would execute the old versions:\n\n" + "\n".join(lines))

    dialog.add_button("Cancel", CANCEL)
    dialog.add_button("Start anyway", START_ANYWAY)
    dialog.add_button("Refresh and start", REFRESH_AND_START)
    dialog.set_default_response(REFRESH_AND_START)

    check = Gtk.CheckButton(label="Don't check for outdated libraries again (when choosing 'Start anyway')")
    dialog.get_message_area().pack_end(check, False, False, 0)
    dialog.show_all()

    response = dialog.run()
    dont_ask_again = check.get_active()
    dialog.destroy()
    return response, dont_ask_again


def confirm_start_despite_outdated_libraries(get_state_machine, refresh_callback):
    """Check for outdated libraries before an execution is started.

    :param get_state_machine: callable returning the state machine that is about to be started.
        It is a callable (not the object itself) because a refresh replaces the state machine.
    :param refresh_callback: callable that triggers the existing "refresh selected state machine" action.
    :return: True if the execution should continue, False if it should be aborted.
    """
    if not global_gui_config.get_config_value(CONFIG_KEY, True):
        return True

    outdated = find_outdated_library_states(get_state_machine().root_state)
    if not outdated:
        return True

    response, dont_ask_again = _ask_user(outdated)

    if response == START_ANYWAY:
        if dont_ask_again:
            global_gui_config.set_config_value(CONFIG_KEY, False)
            global_gui_config.save_configuration()
            logger.info("Check for outdated libraries on start disabled in the GUI config")
        return True

    if response == REFRESH_AND_START:
        refresh_callback()
        # The refresh can be aborted by the user (e.g. cancelling the "unsaved changes" question).
        # In that case we must not silently start the stale state machine.
        if find_outdated_library_states(get_state_machine().root_state):
            logger.info("Start aborted: state machine still contains outdated libraries")
            return False
        return True

    return False  # Cancel, or dialog closed

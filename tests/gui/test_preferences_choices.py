# Copyright (C) 2014-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Code creation and review were performed with the assistance of generative AI.


def test_logging_level_drop_down(gui):
    """LOGGING_LEVEL is chosen from a drop-down list of the allowed levels in the core config of the preferences"""
    from gi.repository import Gtk
    from rafcon.gui.controllers.menu_bar import MenuBarController
    from rafcon.utils import log

    gui(MenuBarController.on_menu_preferences_activate, None)
    ctrl = gui.singletons.main_window_controller.get_controller('preferences_window_ctrl')
    store = ctrl.core_list_store
    renderer = ctrl.view['core_config_choice_renderer']
    row = next(i for i, r in enumerate(store) if r[ctrl.KEY_STORAGE_ID] == 'LOGGING_LEVEL')

    # the row shows the drop-down, not the text field or the check box
    assert store[row][ctrl.CHOICE_VISIBLE_STORAGE_ID]
    assert not store[row][ctrl.TEXT_VISIBLE_STORAGE_ID]
    assert not store[row][ctrl.TOGGLE_VISIBLE_STORAGE_ID]
    # all other rows keep their text field or check box
    assert not any(r[ctrl.CHOICE_VISIBLE_STORAGE_ID] for i, r in enumerate(store) if i != row)

    def open_drop_down():
        combo = Gtk.ComboBox()
        ctrl._on_choice_editing_started(renderer, combo, str(row), store)
        return [r[0] for r in combo.get_model()], combo.get_active()

    choices, active = gui(open_drop_down)
    assert choices == ['None'] + list(log.LOGGING_LEVEL_NAMES)
    assert choices[active] == 'None'  # the current value is selected

    gui(renderer.emit, 'edited', str(row), 'INFO')
    assert ctrl.core_config_model.preliminary_config['LOGGING_LEVEL'] == 'INFO'
    gui(renderer.emit, 'edited', str(row), 'None')
    assert 'LOGGING_LEVEL' not in ctrl.core_config_model.preliminary_config or \
        ctrl.core_config_model.preliminary_config['LOGGING_LEVEL'] is None

    gui(ctrl._on_cancel_button_clicked)

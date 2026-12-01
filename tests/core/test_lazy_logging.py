# Copyright (C) 2014-2026 DLR
#
# All rights reserved. This program and the accompanying materials are made
# available under the terms of the Eclipse Public License v1.0 which
# accompanies this distribution, and is available at
# http://www.eclipse.org/legal/epl-v10.html
#
# Code creation and review were performed with the assistance of generative AI.

import logging

from rafcon.core.global_variable_manager import GlobalVariableManager
from rafcon.utils import log
from rafcon.utils.timer import measure_time


class _ExpensiveObject:
    """Test helper that tracks __str__/__repr__ calls."""

    def __init__(self):
        self.format_calls = 0

    def __str__(self):
        self.format_calls += 1
        return "expensive_str"

    def __repr__(self):
        self.format_calls += 1
        return "expensive_repr"


def test_gvm_set_variable_lazy_debug_logging(caplog):
    gvm_logger = logging.getLogger("rafcon.core.global_variable_manager")
    prev_level = gvm_logger.level
    try:
        gvm = GlobalVariableManager.instance()
        obj = _ExpensiveObject()

        gvm_logger.setLevel(logging.INFO)
        with caplog.at_level(logging.INFO, logger="rafcon.core.global_variable_manager"):
            gvm.set_variable("lazy_key", obj)
        assert obj.format_calls == 0

        gvm_logger.setLevel(logging.DEBUG)
        with caplog.at_level(logging.DEBUG, logger="rafcon.core.global_variable_manager"):
            gvm.set_variable("lazy_key", obj)
        assert obj.format_calls >= 1
        assert "Global variable 'lazy_key' was set to value 'expensive_str' with type 'NoneType'" in caplog.text
    finally:
        gvm_logger.setLevel(prev_level)


def test_verbose_logger_is_lazy(caplog):
    test_logger = log.get_logger("rafcon.test.lazy_verbose")
    prev_level = test_logger.level
    try:
        obj = _ExpensiveObject()

        test_logger.setLevel(logging.DEBUG)
        test_logger.verbose("value: %s", obj)
        assert obj.format_calls == 0

        test_logger.setLevel(logging.VERBOSE)
        with caplog.at_level(logging.VERBOSE, logger="rafcon.test.lazy_verbose"):
            test_logger.verbose("value: %s", obj)
        assert obj.format_calls >= 1
        assert "value: expensive_str" in caplog.text
    finally:
        test_logger.setLevel(prev_level)


def test_measure_time_skips_formatting_when_verbose_disabled(caplog):
    timer_logger = logging.getLogger("rafcon.utils.timer")
    prev_level = timer_logger.level

    @measure_time
    def _identity(val):
        return val

    try:
        obj = _ExpensiveObject()

        timer_logger.setLevel(logging.INFO)
        assert _identity(obj) is obj
        assert obj.format_calls == 0

        timer_logger.setLevel(logging.VERBOSE)
        with caplog.at_level(logging.VERBOSE, logger="rafcon.utils.timer"):
            assert _identity(obj) is obj
        assert obj.format_calls >= 1
        assert "Profiler: _identity" in caplog.text
    finally:
        timer_logger.setLevel(prev_level)


def test_lazy_logging_handles_tuples_dicts_and_percent_values(caplog):
    test_logger = log.get_logger("rafcon.test.edge_cases")
    prev_level = test_logger.level
    try:
        test_logger.setLevel(logging.DEBUG)
        with caplog.at_level(logging.DEBUG, logger="rafcon.test.edge_cases"):
            test_logger.debug("pos %s len %s", (10, 20), 5)
            test_logger.debug("dict %s", {"k": "v"})
            test_logger.debug("percent %s", "100% ok")
        assert "pos (10, 20) len 5" in caplog.text
        assert "dict {'k': 'v'}" in caplog.text
        assert "percent 100% ok" in caplog.text
    finally:
        test_logger.setLevel(prev_level)

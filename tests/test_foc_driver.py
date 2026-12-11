"""GenericFOCDriver under the shared FOC driver ruler (docs/peps/0004); driver_moteus runs the same ruler on its twin.

    cd ~/robot_drivers && uv run --project . --group dev pytest -q tests/test_foc_driver.py
"""

from __future__ import annotations

import warnings

import pytest

from robot_drivers.foc_rulers import FocDriverRulers
from robot_drivers.generic import GenericFOCDriver


class TestGenericFOCDriverIsAFocDriver(FocDriverRulers):
    def make_driver(self, model):
        return GenericFOCDriver("hinge", model=model)


class _IgnoresItsModel(GenericFOCDriver):
    """A mutant: answers the outside, but never pushes on its model."""

    def _command(self, command):
        self._t += self.period_s


def test_the_ruler_can_fail_a_driver_that_ignores_its_model():
    ruler = TestGenericFOCDriverIsAFocDriver()
    ruler.make_driver = lambda model: _IgnoresItsModel("hinge", model=model)
    from robot_drivers.foc_rulers import MODELS, RulerClock

    clock = RulerClock()
    driver = ruler.make_driver(MODELS["rigid_part"](clock))
    with pytest.raises(AssertionError):
        ruler.test_drives_its_model_to_a_position((driver, driver.model, clock))


def test_the_old_name_still_imports_and_says_the_new_one():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        from robot_drivers import GenericServo
        from robot_drivers.generic import GenericServo as from_module
    assert GenericServo is GenericFOCDriver and from_module is GenericFOCDriver
    assert any(issubclass(w.category, DeprecationWarning) and "GenericFOCDriver" in str(w.message) for w in caught)

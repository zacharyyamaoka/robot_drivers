"""The surface check names a missing utility method (it said "[] missing" when only reboot() was absent)."""

import pytest

from robot_drivers import SERVO, GenericServoDriver
from robot_drivers.conformance import Case, check_surface


class NoRebootMethod:
    """A servo whose reboot() method is gone, everything else forwarded."""

    def __init__(self):
        self._driver = GenericServoDriver("hinge")

    def __getattr__(self, name):
        if name == "reboot":
            raise AttributeError(name)
        return getattr(self._driver, name)


def test_surface_names_the_missing_utility_method():
    with pytest.raises(AssertionError, match=r"\['reboot'\] missing"):
        check_surface(Case("no reboot", SERVO, make=NoRebootMethod))

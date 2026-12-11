"""
01 · One ruler for every driver
===============================

The servo outside's conformance suite on the stock ideal servo: every check passes or is not applicable, never skipped
silently. A vendor driver runs exactly these checks on its firmware twin.
"""

import matplotlib.pyplot as plt

from robot_drivers import SERVO, IdealServo
from robot_drivers.conformance import Case, run_case

case = Case("ideal servo", SERVO, make=lambda: IdealServo("hinge"))
outcomes = list(run_case(case))
for outcome in outcomes:
    print(f"{outcome.check:<20} {outcome.result}")

colours = {"pass": "#2e7d32", "n/a": "#9e9e9e", "fail": "#c62828"}
figure, axes = plt.subplots(figsize=(6.4, 4))  # 16:10, the shape of a gallery card
names = [outcome.check for outcome in outcomes]
axes.barh(names, [1] * len(names), color=[colours[outcome.result] for outcome in outcomes])
axes.invert_yaxis()
axes.set_xticks([])
axes.set_title("SERVO conformance on IdealServo (green = pass, grey = n/a)")
figure.tight_layout()
plt.show()

"""
03 · The suite catches broken drivers
=====================================

A conformance suite that only ever says pass proves nothing. Here four servo drivers go through the same
`check(ServoDriver, make)`: the stock `GenericServoDriver`, and three that each break one promise a real driver can
break: one ignores its commands, one forgets its settings on reboot, one leaves the joint somewhere else after its
identify wiggle. Each goes red on exactly the check that owns that promise, and says why.
"""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from robot_msgs.control import ServoCommand

from robot_drivers import GenericServoDriver, ServoDriver, check


class IgnoresCommands(GenericServoDriver):
    def command(self, command):
        pass  # the bus write never happens


class ForgetsSettingsOnReboot(GenericServoDriver):
    def _reboot(self):
        live = self.settings()
        super()._reboot()
        self.configure(live)  # restores the LIVE settings, not the stored ones


class IdentifyDrifts(GenericServoDriver):
    def _identify(self):
        values = super()._identify()
        self.step_to(self.read().position[0] + 0.1)  # ends 5.7 deg away from where it started
        return values

    def step_to(self, target):
        for _ in range(100):
            self.command(ServoCommand(name=(self.name,), position=np.array([target])))


drivers = [GenericServoDriver, IgnoresCommands, ForgetsSettingsOnReboot, IdentifyDrifts]
reports = [check(ServoDriver, lambda driver=driver: driver("hinge"), name=driver.__name__) for driver in drivers]
for report in reports:
    print(report)
    for name, why in report.failed:
        print(f"  {name}: {why}")

checks = [outcome.check for outcome in reports[0].outcomes]
code = {"pass": 0, "n/a": 1, "fail": 2}
grid = [[code[outcome.result] for outcome in report.outcomes] for report in reports]

figure, axes = plt.subplots(figsize=(8, 5))  # 16:10, the shape of a gallery card
axes.imshow(grid, cmap=ListedColormap(["#2e7d32", "#bdbdbd", "#c62828"]), vmin=0, vmax=2, aspect="auto")
axes.set_xticks(range(len(checks)), checks, rotation=60, ha="right", fontsize=10)
axes.set_yticks(range(len(reports)), [report.name for report in reports], fontsize=11)
for row, report in enumerate(reports):
    for column, outcome in enumerate(report.outcomes):
        if outcome.result == "fail":
            axes.text(column, row, "✗", ha="center", va="center", color="white", fontsize=14, fontweight="bold")
axes.set_title("check(ServoDriver, make): green pass · grey n/a · red fail", fontsize=13)
figure.tight_layout()
plt.show()

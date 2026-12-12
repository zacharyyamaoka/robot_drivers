"""
04 · Every part type, its stock driver, one suite
=================================================

robot_drivers has a protocol for every part type a driver talks to, and a stock `Generic…Driver` for each that
connects to nothing real. This runs `check(protocol, make)` on every one: the same 17 checks, every type. Green is a
pass, grey a check with nothing to act on for that type (a camera takes no command; only an encoder has a zero
offset), never counted as a pass. A vendor driver of the same type runs exactly the same row.
"""

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

import robot_drivers
from robot_drivers import CONTRACTS, check

NAMES = {"servo": "hinge", "gripper": "jaw", "conveyor": "belt", "encoder": "shaft", "can_bus": "can0"}


def stock(contract):
    driver = getattr(robot_drivers, "Generic" + contract.protocol.__name__)
    name = NAMES.get(contract.part_type, "front" if contract.part_type == "camera" else contract.part_type)
    if contract.part_type == "switch":
        return lambda: driver("lamps", contract.kind)
    return lambda: driver(name)


reports = {key: check(contract.protocol, stock(contract)) for key, contract in CONTRACTS.items()}
for key, report in reports.items():
    print(f"{key:22} {report}")

checks = [outcome.check for outcome in next(iter(reports.values())).outcomes]
code = {"pass": 0, "n/a": 1, "fail": 2}
grid = [[code[outcome.result] for outcome in report.outcomes] for report in reports.values()]

figure, axes = plt.subplots(figsize=(8, 5))  # 16:10, the shape of a gallery card
axes.imshow(grid, cmap=ListedColormap(["#2e7d32", "#bdbdbd", "#c62828"]), vmin=0, vmax=2, aspect="auto")
axes.set_xticks(range(len(checks)), checks, rotation=60, ha="right", fontsize=9)
axes.set_yticks(range(len(reports)), [CONTRACTS[key].protocol.__name__ for key in reports], fontsize=9)
axes.set_title(f"{len(reports)} driver types × {len(checks)} checks on the stock drivers (green pass · grey n/a)",
               fontsize=12)
figure.tight_layout()
plt.show()

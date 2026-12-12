"""The fake driver's two builders: an owner Deployment of one Echo box, and an ideal servo part. No device is opened."""

from __future__ import annotations

import dataclasses
import json
import os

import like_keras as lk
from robot_msgs.std import Header

HELD: list = []  # what the owner holds for the process's life, as driver_moteus_owner.launch's rack locks
ROWS_ENV = "FAKE_LAUNCHER_ROWS"  # where Echo appends each command it takes (JSON rows {"pid", "stamp"})


class Echo(lk.Component):
    command = lk.In(Header, optional=True)
    state = lk.Out(Header)

    @dataclasses.dataclass(frozen=True)
    class Params:
        rows: str = ""

    def forward(self, command):
        if command is not None and self.params.rows:
            with open(self.params.rows, "a") as file:
                file.write(json.dumps({"pid": os.getpid(), "stamp": command.stamp}) + "\n")
        return Header(stamp=float(os.getpid()))


def deployment(device) -> lk.Deployment:
    """The owner builder: (device) -> an unstarted Deployment."""
    HELD.append(open(os.devnull))  # noqa: SIM115 - held, as a device lock is
    system = lk.System("fake_owner")
    box = system.add(Echo(rows=os.environ.get(ROWS_ENV, "")), "box")
    system.expose(box.command, box.state)
    built = lk.Deployment(system)
    built.place(system.box, hz=100)
    return built


def part(device):
    """The part callable: (device) -> the driver (robot_drivers' ideal servo twin)."""
    from robot_drivers import IdealServo

    return IdealServo("fake_joint")

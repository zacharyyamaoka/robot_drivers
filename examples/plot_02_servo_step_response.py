"""
02 · One protocol, three physics: a servo step response
=======================================================

`GenericServoDriver` connects to nothing real; underneath it is a robot_models physics model, and `model=` /
`parameters=` swap it. The same `ServoCommand` steps three of them from 0 to 0.5 rad: the ideal joint (rung M0, the
default), a rung with friction (M2.coulomb_viscous), and a hand-written pendulum under the generic driver's textbook
PD loop. All three are `ServoDriver`s and all three pass the same 15 checks; the physics is what differs.
"""

import math

import matplotlib.pyplot as plt
import numpy as np
from robot_models import IntegratedServo
from robot_msgs.control import ServoCommand

from robot_drivers import GenericServoDriver, ServoDriver, check


class Pendulum:
    """A joint carrying a pendulum: inertia (kg.m^2), viscous damping (N.m.s/rad) and gravity (N.m at 90 deg). The float
    joint shape a FOC driver's model slot takes: `position_rad`, `velocity_rad_s`, `step(torque, dt)`."""

    def __init__(self, inertia=0.01, damping=0.05, gravity_nm=0.3):
        self.inertia, self.damping, self.gravity_nm = inertia, damping, gravity_nm
        self.position_rad = 0.0
        self.velocity_rad_s = 0.0

    def step(self, torque_nm, dt_s):
        load = self.gravity_nm * math.sin(self.position_rad) + self.damping * self.velocity_rad_s
        self.velocity_rad_s += (torque_nm - load) / self.inertia * dt_s
        self.position_rad += self.velocity_rad_s * dt_s


servos = {
    "ideal joint (M0, default)": lambda: GenericServoDriver("hinge"),
    "friction (M2.coulomb_viscous)": lambda: GenericServoDriver("hinge", parameters=IntegratedServo.m2.coulomb_viscous(
        output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.4, viscous_friction=0.2)),
    "pendulum under PD (model=)": lambda: GenericServoDriver("hinge", model=Pendulum()),
}

TARGET_RAD, DURATION_S = 0.5, 0.6
traces = {}
for label, make in servos.items():
    servo = make()
    command = ServoCommand(name=("hinge",), position=np.array([TARGET_RAD]))
    times, positions = [0.0], [servo.read().position[0]]
    while times[-1] < DURATION_S:
        servo.command(command)
        times.append(times[-1] + servo.period_s)
        positions.append(servo.read().position[0])
    traces[label] = (np.array(times), np.degrees(positions))
    print(f"{label:32} period {servo.period_s * 1e3:4.1f} ms  final {math.degrees(positions[-1]):6.2f} deg  "
          f"{check(ServoDriver, make)}")

figure, axes = plt.subplots(figsize=(8, 5))  # 16:10, the shape of a gallery card
for label, (times, degrees) in traces.items():
    axes.plot(times, degrees, linewidth=2.5, label=label)
axes.axhline(math.degrees(TARGET_RAD), color="grey", linestyle="--", linewidth=1, label="target (28.6 deg)")
axes.set_xlabel("time (s)", fontsize=13)
axes.set_ylabel("joint position (deg)", fontsize=13)
axes.set_title("Same ServoCommand, three physics models", fontsize=15)
axes.legend(fontsize=11, loc="lower right")
axes.grid(alpha=0.3)
figure.tight_layout()
plt.show()

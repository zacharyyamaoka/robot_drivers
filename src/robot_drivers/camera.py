"""The camera's outside, one for every camera: rgb, rgbd and hyperspectral differ only in the frame `read()` returns.

    from robot_drivers import GenericRgbCameraDriver
    from robot_msgs.sensor import CameraConfig
    camera = GenericRgbCameraDriver("front")   # or GenericRgbdCameraDriver, GenericHyperspectralCameraDriver
    camera.read()                              # Image | RgbdFrame | SpectralFrame
    camera.camera_info()                       # robot_msgs CameraInfo
    camera.configure(CameraConfig(exposure_time=0.004))
    camera.run("identify")                     # Identify (snapshot)

WHY one outside (Zach, Daily Note 2026-11-29: "all cameras should look the same from the outside"; a sensor has no
command(), "but it doesn't mean you don't write config information and other things to it"): the settings are robot_msgs'
`CameraConfig` (exposure_time s, gain dB, white_balance K, ...), the same dataclass on every camera; a vendor knob is
an extra setting, never a new call. A simulated camera advances one frame per `read()`.

`RgbdFrame` is robot_msgs' `sensor.RgbdFrame` (since robot_msgs 0.29), re-exported here: the same class, so `isinstance`
holds across both import paths and like_keras can record and transport an RGBD camera's reads. `SpectralFrame` is the one
frame robot_msgs has no message for yet. WHY here and not invented per driver: it is made of robot_msgs parts (a cube
with its `Header`) and is proposed for robot_msgs.sensor (docs/peps/0005-part-outsides.md, stock change); until then it
lives here, frozen like a robot_msgs message.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, TypeVar, runtime_checkable

import numpy as np
# WHY re-exported, not a copy (2026-12-10, PEP 0005 stock change): like_keras records/transports only robot_msgs messages.
from robot_msgs.sensor import CameraInfo, CameraConfig, Image, RgbdFrame
from robot_msgs.std import Header

from robot_models.interfaces.core import Part, UtilityResult
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility
from robot_drivers.pages import CAMERA_HYPERSPECTRAL_PAGE, CAMERA_RGB_PAGE, CAMERA_RGBD_PAGE


@dataclass(frozen=True, eq=False, kw_only=True)
class SpectralFrame:
    """A spectral cube: `data` is (lines, pixels, bands), `wavelengths` the band centres in m (SI), increasing.

    A line-scan (pushbroom) camera's read is `lines` lines of `pixels` across the belt; a snapshot imager's is its rows.
    """

    data: np.ndarray
    wavelengths: np.ndarray
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        data = np.array(self.data, copy=True)
        wavelengths = np.array(self.wavelengths, dtype=float, copy=True)
        if data.ndim != 3:
            raise ValueError(f"SpectralFrame.data must be (lines, pixels, bands), got shape {data.shape}")
        if wavelengths.ndim != 1 or len(wavelengths) != data.shape[2]:
            raise ValueError(f"SpectralFrame.wavelengths must name each of {data.shape[2]} bands, got {wavelengths.shape}")
        if not (np.all(np.isfinite(wavelengths)) and np.all(wavelengths > 0) and np.all(np.diff(wavelengths) > 0)):
            raise ValueError("SpectralFrame.wavelengths must be finite, positive and increasing (m)")
        data.setflags(write=False)
        wavelengths.setflags(write=False)
        object.__setattr__(self, "data", data)
        object.__setattr__(self, "wavelengths", wavelengths)

    @property
    def bands(self) -> int:
        return int(self.data.shape[2])


Frame = TypeVar("Frame", Image, RgbdFrame, SpectralFrame, covariant=True)
CAMERA_FRAMES: dict[str, type] = {"rgb": Image, "rgbd": RgbdFrame, "hyperspectral": SpectralFrame}
"""Camera kind -> the frame its `read()` returns. The only thing that differs between cameras."""


@runtime_checkable
class CameraDriver(Part, Protocol[Frame]):
    """The calls every camera answers, any kind: what a wrapper over "a camera" (TriggeredCamera) needs. Not a driver
    type of its own: a driver claims one of the kinds below, whose `read()` names its frame."""

    kind: str  # "rgb" | "rgbd" | "hyperspectral"

    def read(self) -> Frame: ...

    def camera_info(self) -> CameraInfo: ...

    def settings(self) -> CameraConfig: ...

    def configure(self, changes: CameraConfig) -> CameraConfig: ...

    @utility(title="Check communication", effect="query",
             summary="take one frame and report its size and how fast it came")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart the camera: the stream drops and comes back at the stored settings")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (snapshot)", effect="interrupts", summary="take one frame and report what it shows")
    def identify(self) -> UtilityResult: ...


UTILITIES = utilities_of(CameraDriver)
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)


# WHY one protocol per kind (proposal B, 2026-12-11): with one Camera[Frame] the read type was a TypeVar and the kind
# lived only in the hand-written Contract; a kind's own protocol names its frame, so its Contract is derived.


@driver_type("camera", page=CAMERA_RGB_PAGE, kind="rgb")
@runtime_checkable
class RgbCameraDriver(CameraDriver[Image], Protocol):
    """A colour camera: `read()` -> robot_msgs `Image`."""

    def read(self) -> Image: ...


@driver_type("camera", page=CAMERA_RGBD_PAGE, kind="rgbd")
@runtime_checkable
class RgbdCameraDriver(CameraDriver[RgbdFrame], Protocol):
    """A depth camera: `read()` -> robot_msgs `RgbdFrame` (colour + depth)."""

    def read(self) -> RgbdFrame: ...


@driver_type("camera", page=CAMERA_HYPERSPECTRAL_PAGE, kind="hyperspectral")
@runtime_checkable
class HyperspectralCameraDriver(CameraDriver[SpectralFrame], Protocol):
    """A hyperspectral camera: `read()` -> `SpectralFrame` (lines, pixels, bands)."""

    def read(self) -> SpectralFrame: ...


CAMERA_RGB = RgbCameraDriver.__contract__
CAMERA_RGBD = RgbdCameraDriver.__contract__
CAMERA_HYPERSPECTRAL = HyperspectralCameraDriver.__contract__

CAMERA_DRIVERS: dict[str, type] = {"rgb": RgbCameraDriver, "rgbd": RgbdCameraDriver,
                                   "hyperspectral": HyperspectralCameraDriver}
"""Camera kind -> its driver type."""

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"CameraSettings": ("CameraConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Camera": "CameraDriver", "RgbCamera": "RgbCameraDriver",
                                 "RgbdCamera": "RgbdCameraDriver", "HyperspectralCamera": "HyperspectralCameraDriver"},
                      globals())

__all__ = [
    "CAMERA_DRIVERS", "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "CameraDriver",
    "HyperspectralCameraDriver", "RgbCameraDriver", "RgbdCameraDriver", "RgbdFrame", "SpectralFrame", "UTILITIES",
]

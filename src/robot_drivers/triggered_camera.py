"""A camera that tags a snapshot on a trigger: one API for always-on (stream) and triggered (on_demand) cameras.

    from robot_drivers import GenericRgbdCameraDriver, TriggeredCamera
    camera = TriggeredCamera(GenericRgbdCameraDriver("front"), mode="stream", max_skew_s=0.1)
    camera.trigger(now_s, "clear_view")    # the controller fires this when the arm leaves the view
    camera.read()                          # each stream frame passes through; the first at/after the trigger is tagged
    for tagged in camera.poll():           # TaggedFrame: .tag .frame .frame_stamp_s .skew_s .stale
        ...

WHY the selection rule (pick_loop_agent docs/DESIGN.md §4): the trigger tags the FIRST frame whose stamp is at or after
the trigger stamp, never an earlier one -- a frame exposed 30 ms before the trigger can still show the arm. "Within
max_skew_s" is the alarm, not the selection rule: a late frame is still delivered, flagged `stale`.

WHY the trigger is a plain call (Zach): the camera trigger lives in the low-level controller, not the behaviour tree; this
class only keeps the flag and does the tagging. Pure and synchronous like every part outside (no thread, no callback).

It is still a `CameraDriver`: name, kind, camera_info, settings, configure, utilities, run, status, diagnostics and close are
the wrapped camera's.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Literal

from robot_drivers.camera import CameraDriver
from robot_models.interfaces.core import Utility, UtilityResult

MODES = ("stream", "on_demand")


@dataclass(frozen=True)
class TaggedFrame:
    tag: str
    trigger_stamp_s: float
    frame: Any  # the wrapped camera's frame (Image / RgbdFrame / SpectralFrame)
    frame_stamp_s: float  # frame.header.stamp
    skew_s: float  # frame_stamp_s - trigger_stamp_s (>= 0 in stream mode)
    stale: bool  # skew_s > max_skew_s


@dataclass(frozen=True)
class _PendingTrigger:
    tag: str
    stamp_s: float  # only frames offered after the trigger are checked: none is tagged retroactively


class TriggeredCamera:
    def __init__(self, camera: CameraDriver, *, mode: Literal["stream", "on_demand"] = "stream", max_skew_s: float = 0.1) -> None:
        if mode not in MODES:
            raise ValueError(f"mode {mode!r} is not one of {MODES}")
        self.camera = camera
        self.mode = mode
        self.max_skew_s = float(max_skew_s)
        self._pending: list[_PendingTrigger] = []
        self._tagged: list[TaggedFrame] = []

    # ------------------------------------------------------------------------------------------------ triggering

    @property
    def pending(self) -> tuple[str, ...]:
        return tuple(trigger.tag for trigger in self._pending)

    def trigger(self, stamp_s: float, tag: str) -> TaggedFrame | None:
        """Stream: raise a flag for the next frame at/after `stamp_s`, return None. On demand: capture now and tag it."""
        if self.mode == "on_demand":
            frame = self.camera.read()
            tagged = self._tag(tag, float(stamp_s), frame)
            self._tagged.append(tagged)
            return tagged
        self._pending.append(_PendingTrigger(tag, float(stamp_s)))
        return None

    def offer(self, frame: Any) -> TaggedFrame | None:
        """Pass one stream frame through (in order). Every pending trigger it satisfies takes it; returns the first."""
        frame_stamp_s = _stamp(frame)
        satisfied = [trigger for trigger in self._pending if trigger.stamp_s <= frame_stamp_s]
        if not satisfied:
            return None
        self._pending = [trigger for trigger in self._pending if trigger.stamp_s > frame_stamp_s]
        tagged = [self._tag(trigger.tag, trigger.stamp_s, frame) for trigger in satisfied]
        self._tagged.extend(tagged)
        return tagged[0]

    def read(self) -> Any:
        """The wrapped camera's next frame; in stream mode it is offered for tagging first."""
        frame = self.camera.read()
        if self.mode == "stream":
            self.offer(frame)
        return frame

    def poll(self) -> list[TaggedFrame]:
        """Drain the tagged frames, oldest first."""
        drained, self._tagged = self._tagged, []
        return drained

    def _tag(self, tag: str, trigger_stamp_s: float, frame: Any) -> TaggedFrame:
        frame_stamp_s = _stamp(frame)
        skew_s = frame_stamp_s - trigger_stamp_s
        return TaggedFrame(tag, trigger_stamp_s, frame, frame_stamp_s, skew_s, skew_s > self.max_skew_s)

    # ------------------------------------------------------------------------------------------------ the Camera outside

    @property
    def name(self) -> str:
        return self.camera.name

    @property
    def simulated(self) -> bool:
        return self.camera.simulated

    @property
    def kind(self) -> str:
        return self.camera.kind

    def camera_info(self) -> Any:
        return self.camera.camera_info()

    def settings(self) -> Any:
        return self.camera.settings()

    def configure(self, changes: Any) -> Any:
        return self.camera.configure(changes)

    def status(self) -> str:
        return self.camera.status()

    def diagnostics(self) -> Any:
        return self.camera.diagnostics()

    def utilities(self) -> tuple[Utility, ...]:
        return self.camera.utilities()

    def run(self, name: str, *, dry_run: bool = False) -> UtilityResult:
        return self.camera.run(name, dry_run=dry_run)

    def check_comms(self) -> UtilityResult:
        return self.run("check_comms")

    def reboot(self) -> UtilityResult:
        return self.run("reboot")

    def identify(self) -> UtilityResult:
        return self.run("identify")

    def close(self) -> None:
        self.camera.close()


def _stamp(frame: Any) -> float:
    return float(frame.header.stamp)


__all__ = ["TaggedFrame", "TriggeredCamera"]

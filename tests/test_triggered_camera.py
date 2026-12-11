"""TriggeredCamera: one camera API for always-on (stream) and triggered (on_demand) cameras.

The rule under test (pick_loop_agent docs/DESIGN.md §4): a trigger tags the FIRST frame whose stamp is at or after the
trigger stamp, never an earlier one; a tagged frame later than `max_skew_s` is still delivered, flagged stale.
"""

from __future__ import annotations

import numpy as np
import pytest
from robot_msgs.sensor import CameraSettings, Image
from robot_msgs.std import Header

from robot_drivers import CAMERA_RGB, CAMERA_RGBD, Camera, IdealCamera, TaggedFrame, TriggeredCamera
from robot_drivers.conformance import Case, run_case


def frame_at(stamp_s: float) -> Image:
    return Image(data=np.zeros((2, 2, 3), dtype=np.uint8), encoding="rgb8", header=Header(stamp=stamp_s))


class StampedCamera(IdealCamera):
    """An IdealCamera whose next frame stamps are chosen by the test."""

    def __init__(self, stamps: list[float]) -> None:
        super().__init__("front", "rgb")
        self.stamps = list(stamps)

    def _read(self):
        return frame_at(self.stamps.pop(0))


# ---------------------------------------------------------------------------------------------------- stream mode


def test_stream_tags_first_frame_at_or_after_trigger_never_an_earlier_one() -> None:
    camera = TriggeredCamera(StampedCamera([]), max_skew_s=0.1)
    assert camera.trigger(1.00, "clear_view") is None
    assert camera.pending == ("clear_view",)
    assert camera.offer(frame_at(0.97)) is None  # exposed before the trigger: may still show the arm
    tagged = camera.offer(frame_at(1.03))
    assert isinstance(tagged, TaggedFrame)
    assert (tagged.tag, tagged.trigger_stamp_s, tagged.frame_stamp_s) == ("clear_view", 1.00, 1.03)
    assert tagged.skew_s == pytest.approx(0.03) and not tagged.stale
    assert camera.offer(frame_at(1.06)) is None  # only the first such frame
    assert camera.pending == ()
    assert [t.frame_stamp_s for t in camera.poll()] == [1.03]


def test_frame_exactly_at_trigger_stamp_is_tagged() -> None:
    camera = TriggeredCamera(StampedCamera([]))
    camera.trigger(2.0, "snap")
    tagged = camera.offer(frame_at(2.0))
    assert tagged is not None and tagged.skew_s == 0.0 and not tagged.stale


def test_late_frame_is_delivered_but_flagged_stale() -> None:
    camera = TriggeredCamera(StampedCamera([]), max_skew_s=0.1)
    camera.trigger(1.0, "snap")
    tagged = camera.offer(frame_at(1.25))
    assert tagged is not None and tagged.stale and tagged.skew_s == pytest.approx(0.25)
    assert camera.poll()[0].stale


def test_two_triggers_satisfied_by_one_frame_each_get_a_tag() -> None:
    camera = TriggeredCamera(StampedCamera([]))
    camera.trigger(1.00, "first")
    camera.trigger(1.01, "second")
    tagged = camera.offer(frame_at(1.02))
    assert tagged is not None and tagged.tag == "first"
    drained = camera.poll()
    assert [(t.tag, t.trigger_stamp_s, t.frame_stamp_s) for t in drained] == [("first", 1.00, 1.02), ("second", 1.01, 1.02)]
    assert all(t.frame is drained[0].frame for t in drained)


def test_trigger_with_no_later_frame_stays_pending() -> None:
    camera = TriggeredCamera(StampedCamera([]))
    camera.offer(frame_at(0.5))
    camera.trigger(1.0, "snap")
    assert camera.offer(frame_at(0.9)) is None
    assert camera.pending == ("snap",)
    assert camera.poll() == []


def test_frames_offered_before_a_trigger_are_never_tagged_retroactively() -> None:
    camera = TriggeredCamera(StampedCamera([]))
    camera.offer(frame_at(1.5))   # already seen when the (earlier-stamped) trigger arrives
    camera.trigger(1.0, "snap")
    assert camera.pending == ("snap",)
    tagged = camera.offer(frame_at(1.6))
    assert tagged is not None and tagged.frame_stamp_s == 1.6


def test_stream_read_pulls_from_the_wrapped_camera_and_offers_it() -> None:
    camera = TriggeredCamera(IdealCamera("front", "rgbd"))  # 30 Hz: stamps 1/30, 2/30, ...
    camera.trigger(0.05, "snap")
    first = camera.read()
    assert first.header.stamp == pytest.approx(1 / 30)
    assert camera.pending == ("snap",)
    second = camera.read()
    tagged = camera.poll()
    assert len(tagged) == 1 and tagged[0].frame is second
    assert tagged[0].frame_stamp_s == pytest.approx(2 / 30)


def test_poll_drains() -> None:
    camera = TriggeredCamera(StampedCamera([]))
    camera.trigger(0.0, "a")
    camera.offer(frame_at(0.01))
    assert len(camera.poll()) == 1
    assert camera.poll() == []


# ---------------------------------------------------------------------------------------------------- on_demand mode


def test_on_demand_reads_now_and_tags_that_frame() -> None:
    camera = TriggeredCamera(StampedCamera([1.02]), mode="on_demand", max_skew_s=0.1)
    tagged = camera.trigger(1.00, "clear_view")
    assert tagged is not None and tagged.tag == "clear_view" and tagged.frame_stamp_s == 1.02
    assert not tagged.stale and camera.pending == ()
    assert camera.poll() == [tagged]
    assert camera.poll() == []


def test_on_demand_late_capture_is_stale() -> None:
    camera = TriggeredCamera(StampedCamera([1.5]), mode="on_demand", max_skew_s=0.1)
    tagged = camera.trigger(1.0, "snap")
    assert tagged is not None and tagged.stale


def test_unknown_mode_is_refused() -> None:
    with pytest.raises(ValueError):
        TriggeredCamera(IdealCamera("front", "rgb"), mode="burst")  # type: ignore[arg-type]


# ---------------------------------------------------------------------------------------------------- still a Camera


def test_it_is_still_a_camera_and_delegates_its_outside() -> None:
    inner = IdealCamera("front", "rgb")
    camera = TriggeredCamera(inner)
    assert isinstance(camera, Camera)
    assert camera.name == "front" and camera.kind == "rgb" and camera.simulated is inner.simulated
    assert camera.camera_info() == inner.camera_info()
    applied = camera.configure(CameraSettings(exposure_time=0.002))
    assert applied.exposure_time == 0.002 and inner.settings().exposure_time == 0.002


@pytest.mark.parametrize("contract,kind", [(CAMERA_RGB, "rgb"), (CAMERA_RGBD, "rgbd")])
def test_passes_the_camera_conformance_suite(contract, kind) -> None:
    case = Case(f"triggered {kind}", contract, lambda: TriggeredCamera(IdealCamera("front", kind)))
    failures = [o for o in run_case(case) if o.result == "fail"]
    assert failures == []

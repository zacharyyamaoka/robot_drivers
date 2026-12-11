"""RgbdFrame lives in robot_msgs (0.29) and robot_models re-exports it: one class, so isinstance holds across both paths
and like_keras can record and transport an RGBD camera's reads (it carries only robot_msgs messages)."""

import numpy as np
from robot_msgs import Msg
from robot_msgs.sensor import Image
from robot_msgs.sensor import RgbdFrame as MsgsRgbdFrame

from robot_drivers import IdealCamera
from robot_drivers.camera import CAMERA_FRAMES, RgbdFrame


def test_robot_models_rgbd_frame_is_the_robot_msgs_class():
    assert RgbdFrame is MsgsRgbdFrame
    assert CAMERA_FRAMES["rgbd"] is MsgsRgbdFrame
    assert issubclass(RgbdFrame, Msg)


def test_an_rgbd_camera_read_is_a_robot_msgs_message_that_round_trips():
    frame = IdealCamera("front", "rgbd").read()
    assert isinstance(frame, MsgsRgbdFrame) and isinstance(frame, RgbdFrame)
    assert type(frame).from_dict(frame.to_dict()) == frame


def test_a_frame_built_from_either_path_is_the_same_type():
    color = Image(data=np.zeros((2, 2, 3), np.uint8), encoding="rgb8")
    depth = Image(data=np.zeros((2, 2), np.uint16), encoding="16UC1")
    assert type(RgbdFrame(color=color, depth=depth)) is type(MsgsRgbdFrame(color=color, depth=depth))

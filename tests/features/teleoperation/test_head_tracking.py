import math
import unittest
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from xr_teleop.teleop.utils.head_tracking import (
    HEAD_LIMITS,
    HEAD_POSE_MAX_AGE,
    RelativeHeadTracking,
)


def headset_pose(pitch, yaw, roll=0.0):
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cr, sr = math.cos(roll), math.sin(roll)
    about_up = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    about_left = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    about_forward = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    pose = np.eye(4)
    pose[:3, :3] = about_up @ about_left @ about_forward
    return pose


class RelativeHeadTrackingTests(unittest.TestCase):
    def test_limits_match_r1_a5_in_motor_order(self):
        robot = ElementTree.parse(Path(__file__).resolve().parents[3] / "xr_teleop/assets/r1/r1_a5.urdf")
        for axis, limit in zip(("pitch", "yaw"), HEAD_LIMITS):
            joint = robot.find(f"./joint[@name='head_{axis}_joint']/limit")
            self.assertEqual((float(joint.get("lower")), float(joint.get("upper"))), (-limit, limit))

    def test_first_fresh_view_is_neutral_and_offsets_have_motor_signs(self):
        tracking = RelativeHeadTracking()
        np.testing.assert_allclose(tracking.update(headset_pose(0.3, 0.7), 1.0, 1.0), (0, 0))
        np.testing.assert_allclose(tracking.update(headset_pose(0.5, 0.9), 2.0, 2.0), (0.2, 0.2))
        np.testing.assert_allclose(tracking.update(headset_pose(0.1, 0.4), 3.0, 3.0), (-0.2, -0.3))

    def test_yaw_wraps_and_roll_and_translation_do_not_change_view_direction(self):
        tracking = RelativeHeadTracking()
        tracking.update(headset_pose(0, math.radians(175)), 1.0, 1.0)
        pose = headset_pose(0, math.radians(-175), roll=0.4)
        pose[:3, 3] = (1.0, 2.0, 3.0)
        np.testing.assert_allclose(tracking.update(pose, 2.0, 2.0), (0, math.radians(10)))

    def test_missing_stale_and_invalid_samples_do_not_set_the_reference(self):
        tracking = RelativeHeadTracking()
        pose = headset_pose(0.4, 1.2)
        self.assertIsNone(tracking.update(pose, 0.0, 1.0))
        self.assertIsNone(tracking.update(pose, 1.0, 1.1 + HEAD_POSE_MAX_AGE))
        self.assertIsNone(tracking.update(headset_pose(math.pi / 2, 0), 2.0, 2.0))
        self.assertIsNone(tracking.update(np.full((4, 4), np.nan), 2.0, 2.0))
        self.assertIsNone(tracking.reference)
        np.testing.assert_allclose(tracking.update(pose, 2.0, 2.0), (0, 0))

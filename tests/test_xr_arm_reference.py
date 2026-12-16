import importlib
import sys
from types import ModuleType
import unittest
from unittest.mock import MagicMock, patch

import numpy as np


class XRArmReferenceTests(unittest.TestCase):
    def setUp(self):
        package = "xr_teleop.teleop.televuer.src.televuer"
        vuer_module = ModuleType(package + ".televuer")
        vuer_module.TeleVuer = MagicMock()
        with patch.dict(sys.modules, {vuer_module.__name__: vuer_module}):
            self.wrapper_module = importlib.import_module(package + ".tv_wrapper")
        self.xr = MagicMock(motion_data_ready=True)
        self.xr.left_arm_pose = self.xr_pose([0.4, 0.25, 1.2])
        self.xr.right_arm_pose = self.xr_pose([0.4, -0.25, 1.2])
        self.start = self.xr_pose([0.0, 0.0, 1.6], yaw=np.pi / 2)
        self.xr.head_pose_sample = self.start, 10.0

    def xr_pose(self, position, yaw=0.0, pitch=0.0):
        c, s = np.cos(yaw), np.sin(yaw)
        cp, sp = np.cos(pitch), np.sin(pitch)
        pose = np.eye(4)
        pose[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array(
            [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
        )
        pose[:3, 3] = position
        return self.wrapper_module.T_OPENXR_ROBOT @ pose @ self.wrapper_module.T_ROBOT_OPENXR

    def wrapper(self, lock_arm_reference):
        with patch.object(self.wrapper_module, "TeleVuer", return_value=self.xr):
            return self.wrapper_module.TeleVuerWrapper(False, lock_arm_reference=lock_arm_reference)

    def sample(self, wrapper, now, recenter=False, controller_time=None):
        self.xr.controller_pose_sample = (
            self.xr.left_arm_pose, self.xr.right_arm_pose, now if controller_time is None else controller_time
        )
        with patch.object(self.wrapper_module, "monotonic", return_value=now):
            return wrapper.get_tele_data(recenter_arm_reference=recenter)

    def test_head_motion_does_not_move_wrists_with_a_fixed_reference(self):
        wrapper = self.wrapper(lock_arm_reference=True)
        initial = self.sample(wrapper, 10.0)
        np.testing.assert_allclose(initial.left_wrist_pose[:3, 3], [0.4, -0.4, 0.05])

        self.xr.head_pose_sample = self.xr_pose([0.2, 0.3, 1.4], yaw=0.4, pitch=0.2), 11.0
        moved_head = self.sample(wrapper, 11.0)
        self.assertTrue(moved_head.arm_pose_ready)
        self.assertFalse(np.allclose(initial.head_pose, moved_head.head_pose))
        np.testing.assert_allclose(moved_head.left_wrist_pose, initial.left_wrist_pose)
        np.testing.assert_allclose(moved_head.right_wrist_pose, initial.right_wrist_pose)

        self.xr.left_arm_pose = self.xr_pose([0.5, 0.25, 1.2], yaw=0.25)
        moved_controller = self.sample(wrapper, 12.0)
        np.testing.assert_allclose(moved_controller.left_wrist_pose[:3, 3], [0.4, -0.5, 0.05])
        self.assertFalse(np.allclose(moved_controller.left_wrist_pose[:3, :3], initial.left_wrist_pose[:3, :3]))
        np.testing.assert_allclose(moved_controller.right_wrist_pose, initial.right_wrist_pose)

    def test_arm_targets_wait_for_fresh_reference_and_valid_controllers(self):
        wrapper = self.wrapper(lock_arm_reference=True)
        self.assertFalse(self.sample(wrapper, 11.0).arm_pose_ready)
        self.xr.head_pose_sample = np.zeros((4, 4)), 11.0
        self.assertFalse(self.sample(wrapper, 11.0).arm_pose_ready)
        self.xr.head_pose_sample = self.start, 12.0
        self.assertTrue(self.sample(wrapper, 12.0).arm_pose_ready)
        self.xr.left_arm_pose = np.zeros((4, 4))
        self.assertFalse(self.sample(wrapper, 13.0).arm_pose_ready)

    def test_reentry_uses_new_heading_and_requires_fresh_poses(self):
        wrapper = self.wrapper(lock_arm_reference=True)
        initial = self.sample(wrapper, 10.0)
        self.xr.head_pose_sample = self.xr_pose([0.0, 0.0, 1.6]), 11.0
        self.assertFalse(self.sample(wrapper, 11.0, recenter=True, controller_time=10.0).arm_pose_ready)
        aligned = self.sample(wrapper, 11.1, recenter=True)
        self.assertTrue(aligned.arm_pose_ready)
        self.assertFalse(np.allclose(initial.left_wrist_pose, aligned.left_wrist_pose))
        self.assertFalse(self.sample(wrapper, 12.0, recenter=True).arm_pose_ready)

    def test_dynamic_reference_remains_available_to_other_callers(self):
        wrapper = self.wrapper(lock_arm_reference=False)
        initial = self.sample(wrapper, 10.0)
        self.xr.head_pose_sample = self.xr_pose([0.2, 0.0, 1.6]), 11.0
        moved_head = self.sample(wrapper, 11.0)
        self.assertFalse(np.allclose(initial.left_wrist_pose, moved_head.left_wrist_pose))

    def test_both_wrists_match_original_mapping_with_head_at_calibration_pose(self):
        fixed = self.wrapper(lock_arm_reference=True)
        original = self.wrapper(lock_arm_reference=False)
        self.sample(fixed, 10.0, recenter=True)
        self.xr.left_arm_pose = self.xr_pose([0.32, 0.15, 1.35], yaw=0.3)
        self.xr.right_arm_pose = self.xr_pose([0.28, -0.23, 1.24], pitch=-0.2)
        expected = self.sample(original, 10.1)
        self.xr.head_pose_sample = self.xr_pose([0.1, 0.2, 1.55], yaw=0.9, pitch=0.3), 10.2
        actual = self.sample(fixed, 10.2)
        np.testing.assert_allclose(actual.left_wrist_pose, expected.left_wrist_pose)
        np.testing.assert_allclose(actual.right_wrist_pose, expected.right_wrist_pose)

"""Synthetic depth values require no camera or ROS context."""
import unittest

import numpy as np

from backend.shared.vision.depth import _object_distance, _region_distance


class DepthTests(unittest.TestCase):
    def test_near_cell_rejected_without_valid_disparity(self):
        points = np.zeros((32, 32, 3), dtype=np.float32)
        points[:, :, 2] = 3
        points[:16, :16, 2] = 1
        disparity = np.ones((32, 32), dtype=np.float32)
        args = (points, disparity, (0, 0, 1, 1), .1, 5, 'z')
        self.assertEqual(_region_distance(*args), 1)
        disparity[:16, :16] = 0
        self.assertEqual(_region_distance(*args), 3)
        self.assertEqual(_object_distance(points, disparity, (0, 0, 31, 31), .8, .1, 5, 'z'), 3)
        disparity[:] = 0
        self.assertIsNone(_region_distance(*args))

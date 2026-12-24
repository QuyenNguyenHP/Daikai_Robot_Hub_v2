"""Global localization by scan matching. numpy only, no ROS, no robot motion."""
import math
import unittest

import numpy as np

from backend.features.lidar_slam.scan_matching import Matcher, MatchError

RES = 0.05


def room(width_m, height_m, features=()):
    """Occupancy grid of a walled room, row 0 at the top, origin at (0, 0)."""
    h, w = int(height_m / RES), int(width_m / RES)
    occupied = np.zeros((h, w), dtype=bool)
    occupied[:2, :] = occupied[-2:, :] = occupied[:, :2] = occupied[:, -2:] = True
    for x0, y0, x1, y1 in features:
        occupied[h - 1 - int(y1 / RES):h - int(y0 / RES), int(x0 / RES):int(x1 / RES) + 1] = True
    return occupied, ~occupied


def simulate(occupied, x, y, yaw, beams=360, max_range=8.0):
    """Ray-cast a 360° scan from (x, y, yaw); points in the robot frame."""
    h, _ = occupied.shape
    points = []
    for k in range(beams):
        a = 2 * math.pi * k / beams
        for r in np.arange(0.1, max_range, RES / 2):
            wx, wy = x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)
            row, col = h - 1 - int(wy / RES), int(wx / RES)
            if not (0 <= row < h and 0 <= col < occupied.shape[1]):
                break
            if occupied[row, col]:
                points.append((r * math.cos(a), r * math.sin(a)))
                break
    return np.array(points)


class ScanMatchingTests(unittest.TestCase):
    def test_finds_pose_in_asymmetric_room_even_turned_around(self):
        occupied, free = room(8.0, 5.0, features=[(2.0, 3.5, 2.3, 5.0), (5.5, 0.0, 6.5, 1.2)])
        matcher = Matcher(occupied, free, RES, 0.0, 0.0)
        for x, y, yaw in ((3.1, 2.2, math.radians(164)), (6.0, 3.7, math.radians(-75))):
            with self.subTest(pose=(x, y, yaw)):
                result = matcher.match(simulate(occupied, x, y, yaw))
                self.assertTrue(result['ok'], result)
                self.assertLess(math.hypot(result['x'] - x, result['y'] - y), 0.15)
                error = math.degrees(math.atan2(math.sin(result['yaw'] - yaw), math.cos(result['yaw'] - yaw)))
                self.assertLess(abs(error), 4)

    def test_noisy_scan_with_clutter_still_localizes(self):
        occupied, free = room(8.0, 5.0, features=[(2.0, 3.5, 2.3, 5.0), (5.5, 0.0, 6.5, 1.2)])
        x, y, yaw = 4.0, 2.0, math.radians(175)
        rng = np.random.default_rng(1)
        points = simulate(occupied, x, y, yaw)
        points = points + rng.normal(0.0, 0.03, points.shape)
        clutter = rng.uniform(-1.0, 1.0, (len(points) // 10, 2))  # people and chairs: 10% stray points
        result = Matcher(occupied, free, RES, 0.0, 0.0).match(np.vstack([points, clutter]))
        self.assertTrue(result['ok'], result)
        self.assertLess(math.hypot(result['x'] - x, result['y'] - y), 0.15)
        error = math.degrees(math.atan2(math.sin(result['yaw'] - yaw), math.cos(result['yaw'] - yaw)))
        self.assertLess(abs(error), 4)

    def test_symmetric_room_is_refused(self):
        occupied, free = room(6.0, 4.0)
        result = Matcher(occupied, free, RES, 0.0, 0.0).match(simulate(occupied, 3.0, 2.0, 0.3))
        self.assertFalse(result['ok'])
        self.assertIn('symmetric', result['reason'])

    def test_scan_from_another_place_is_refused(self):
        occupied, free = room(8.0, 5.0, features=[(2.0, 3.5, 2.3, 5.0)])
        other, _ = room(3.0, 9.0, features=[(1.0, 2.0, 1.4, 2.4), (0.0, 6.0, 1.2, 6.3)])
        result = Matcher(occupied, free, RES, 0.0, 0.0).match(simulate(other, 1.8, 4.0, 1.0))
        self.assertFalse(result['ok'])

    def test_too_few_points_raises(self):
        occupied, free = room(4.0, 4.0)
        with self.assertRaises(MatchError):
            Matcher(occupied, free, RES, 0.0, 0.0).match(np.zeros((10, 2)))


if __name__ == '__main__':
    unittest.main()

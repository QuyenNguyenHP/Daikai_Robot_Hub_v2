import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from backend.features.lidar_slam.imu_odometry import ImuOdometry, heading_at
from backend.features.lidar_slam.navigation import RobotNavigationService
from backend.features.lidar_slam.service import COAST_S, Ros2LidarService


def rows(heading, start=0.0, end=10.0, held=False, period=0.05):
    count = int(round((end - start) / period)) + 1
    return [(start + i * period, heading(start + i * period), held) for i in range(count)]


class ImuOdometryTests(unittest.TestCase):
    def run_scans(self, laser, imu, end=6.0):
        odometry = ImuOdometry()
        for i in range(int(end * 10) + 1):
            at = i / 10
            odometry.update(at, laser(at), [r for r in imu if at - 1 <= r[0] <= at + 0.04])
        return odometry

    def test_turn_on_the_spot_neither_lags_nor_drifts(self):
        # As in the trace: rf2o lags 0.15 s and moves 0.1 m/s although the robot only turns.
        def laser(at):
            return 0.1 * at, 0.05 * at, -max(0.0, at - 0.15)
        x, y, yaw = self.run_scans(laser, rows(lambda at: -at, held=True)).pose
        self.assertAlmostEqual(math.hypot(x, y), 0.0, places=6)
        self.assertAlmostEqual(math.cos(yaw + 6.0), 1.0, places=5)

    def test_driving_uses_the_laser_distance_along_the_imu_heading(self):
        # rf2o believes it goes straight; the robot curves with 0.2 rad/s.
        odometry = self.run_scans(lambda at: (0.4 * at, 0.0, 0.0), rows(lambda at: 0.2 * at))
        x, y, yaw = odometry.pose
        self.assertAlmostEqual(yaw, 1.2, places=4)
        self.assertAlmostEqual(x, 2 * math.sin(1.2), delta=0.01)
        self.assertAlmostEqual(y, 2 * (1 - math.cos(1.2)), delta=0.01)
        self.assertAlmostEqual(odometry.velocity[0], 0.4, places=4)
        self.assertEqual(odometry.source, 'imu')

    def test_without_imu_or_after_an_imu_reset_the_laser_is_used(self):
        def laser(at):
            return 0.4 * at, 0.0, 0.0
        old = rows(lambda at: 0.0, end=1.0)
        for imu in ([], old):
            odometry = self.run_scans(laser, imu)
            self.assertEqual(odometry.source, 'lidar')
            self.assertAlmostEqual(odometry.pose[0], 2.4, places=6)
        jump = self.run_scans(laser, rows(lambda at: 2.0 if at > 3 else 0.0))
        self.assertAlmostEqual(jump.pose[2], 0.0, places=6)

    def test_heading_wraps_and_stale_rows_are_refused(self):
        self.assertAlmostEqual(math.cos(heading_at([(0, 3.1, False), (0.1, -3.1, False)], 0.05)[0]), -1.0, places=3)
        self.assertIsNone(heading_at([(0, 1.0, False)], 0.5))
        self.assertIsNone(heading_at([(0, 1.0, False), (2.0, 1.0, False)], 1.0))


class ImuHandoverTests(unittest.TestCase):
    def test_position_is_held_only_after_the_session_stopped_driving(self):
        with tempfile.TemporaryDirectory() as root:
            service = Ros2LidarService(maps_directory=root)
            service._directory = SimpleNamespace(name=root)

            def held(sent, later=0.0):
                service.sent_velocity = lambda: sent
                service._translated_at -= later
                service.record_imu(0.5)
                return json.loads((Path(root) / 'imu.json').read_text())['rows'][-1][2]
            self.assertFalse(held(None))
            self.assertFalse(held((0.4, 0.0, 0.1)))
            self.assertFalse(held((0.0, 0.0, -1.0)))                    # still coasting
            self.assertTrue(held((0.0, 0.0, -1.0), later=COAST_S + 0.1))
            self.assertFalse(held((0.4, 0.0, 0.0)))
            self.assertFalse(held(None, later=5.0))                     # Console may drive the robot
            service._directory = None

    def test_sent_velocity_needs_a_running_session(self):
        service = RobotNavigationService(Mock(), Mock(last_stream_velocity=(0.0, 0.0, 1.0)))
        self.assertIsNone(service.sent_velocity())


if __name__ == '__main__':
    unittest.main()

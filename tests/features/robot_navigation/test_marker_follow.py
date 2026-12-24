import unittest
from unittest.mock import Mock

from backend.features.robot_navigation.auto_walk import RobotAutoWalkService
from backend.shared.vision.marker import detect_marker, follow_velocity


class MarkerFollowTests(unittest.TestCase):
    def setUp(self):
        self.settings = dict(forward_speed_m_s=0.2, turn_speed_rad_s=0.3,
                             follow_distance_m=1.0, clearance_m=0.5)

    def test_direction_speed_and_obstacle_limits(self):
        marker = dict(distance_m=2.0, bearing_rad=0.2)
        vx, omega = follow_velocity(marker, 3.0, self.settings)
        self.assertEqual(vx, 0.2)
        self.assertLess(omega, 0)
        for clearance in (None, 0.2, float('nan')):
            self.assertEqual(follow_velocity(marker, clearance, self.settings)[0], 0)
        marker['bearing_rad'] = -0.8
        vx, omega = follow_velocity(marker, 3.0, self.settings)
        self.assertEqual(vx, 0)
        self.assertEqual(omega, 0.3)

    def test_holds_distance_and_rejects_bad_measurements(self):
        for distance in (0.7, 1.0, float('nan')):
            self.assertEqual(follow_velocity(dict(distance_m=distance, bearing_rad=0), 3, self.settings), (0, 0))

    def test_approaches_point_six_with_hysteresis_and_speed_cap(self):
        self.settings['follow_distance_m'] = 0.6
        marker = dict(distance_m=1.0, bearing_rad=0)
        self.assertEqual(follow_velocity(marker, 2, self.settings), (0.2, 0))
        marker['distance_m'] = 0.68
        self.assertEqual(follow_velocity(marker, 2, self.settings), (0, 0))
        self.assertEqual(follow_velocity(marker, 2, self.settings, moving=True), (0.06, 0))
        marker['distance_m'] = 0.65
        self.assertEqual(follow_velocity(marker, 2, self.settings, moving=True), (0, 0))
        marker['distance_m'] = 0.71
        self.settings['forward_speed_m_s'] = 0.03
        self.assertEqual(follow_velocity(marker, 2, self.settings)[0], 0.03)
        self.assertEqual(follow_velocity(marker, 0.3, self.settings)[0], 0)

    def test_default_follow_distance_is_point_six(self):
        from backend.features.robot_navigation.schemas import AutoWalkRequest
        self.assertEqual(AutoWalkRequest().follow_distance_m, 0.6)
        self.assertEqual(RobotAutoWalkService.default_settings()['follow_distance_m'], 0.6)

    def test_missing_marker_never_moves_and_releases_camera(self):
        detector, controller = Mock(), Mock()
        detector.status.return_value = {'frame_sequence': 0}
        walk = RobotAutoWalkService(detector, controller)
        walk._settings.update(self.settings)
        detector.status.return_value = {
            'frame_sequence': 0, 'depth_frame_sequence': 0, 'connected': True,
            'last_frame_age_seconds': 0,
        }
        targets = []
        def stream(target, *, stop_event):
            detector.status.return_value['frame_sequence'] = 1
            detector.status.return_value['depth_frame_sequence'] = 1
            targets.append(target(0.05))
            stop_event.set()
        controller.stream_velocity.side_effect = stream
        walk._settings['mode'] = 'follow_marker'
        walk._run()
        self.assertEqual(targets, [(0, 0, 0)])
        controller.execute_velocity.assert_not_called()
        detector.release_depth_consumer.assert_called_once_with('autonomous_marker')

    def test_generated_aruco_target_and_invalid_depth(self):
        import cv2
        import numpy as np
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        def image_for(marker_id):
            if hasattr(cv2.aruco, 'generateImageMarker'):
                code = cv2.aruco.generateImageMarker(dictionary, marker_id, 120)
            else:
                code = cv2.aruco.drawMarker(dictionary, marker_id, 120)
            gray = np.full((200, 200), 255, dtype=np.uint8)
            gray[40:160, 40:160] = code
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        points = np.zeros((200, 200, 3), dtype=np.float32)
        points[:, :, 0], points[:, :, 2] = 0.2, 2.0
        marker = detect_marker(image_for(0), points, cv2, np)
        self.assertAlmostEqual(marker['distance_m'], 2)
        self.assertGreater(marker['bearing_rad'], 0)
        self.assertIsNone(detect_marker(image_for(1), points, cv2, np))
        self.assertIsNone(detect_marker(image_for(0), points, cv2, np, np.zeros((200, 200))))
        points[:] = np.nan
        self.assertIsNone(detect_marker(image_for(0), points, cv2, np))

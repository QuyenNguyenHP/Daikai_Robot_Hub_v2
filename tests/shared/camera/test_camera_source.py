import threading
import unittest
from unittest.mock import Mock

from backend.shared.vision.stereo_detection import (
    RobotStereoDetectionService,
    RobotStereoError,
    RobotStereoStateError,
)


class CameraSourceTests(unittest.TestCase):
    def test_rgb_only_rejects_depth_consumer_before_starting_worker(self):
        ros = Mock()
        ros.status.return_value = {'depth_enabled': False}
        service = RobotStereoDetectionService(ros_camera=ros)
        service.camera_source = 'd415'
        with self.assertRaisesRegex(RobotStereoStateError, 'RGB-only'):
            service.acquire_depth_consumer('autonomous_walk')
        self.assertFalse(service._depth_consumers)
        self.assertIsNone(service._thread)

    def test_d415_depth_does_not_require_robot_calibration(self):
        ros = Mock()
        ros.configuration_error.return_value = None
        service = RobotStereoDetectionService(ros_camera=ros)
        service.camera_source = 'stereo'
        service.set_camera_source("d415")
        self.assertIsNone(service._configuration_error("depth"))
        ros.configuration_error.return_value = 'ROS2 missing'
        self.assertEqual(service._configuration_error('depth'), 'ROS2 missing')

    def test_realsense_cannot_fall_back_to_direct_usb(self):
        service = RobotStereoDetectionService()
        service.set_camera_source('d415')
        self.assertIn('ROS2', service._configuration_error('depth'))

    def test_switch_rejects_active_depth_consumer(self):
        service = RobotStereoDetectionService()
        service._depth_consumers.add("autonomous_walk")
        with self.assertRaises(RobotStereoStateError):
            service.set_camera_source("d415")
        self.assertEqual(service.camera_source, "stereo")

    def test_switch_rejects_running_worker(self):
        service = RobotStereoDetectionService()
        service._thread = threading.current_thread()
        with self.assertRaises(RobotStereoStateError):
            service.set_camera_source("d415")

    def test_switch_clears_old_depth_and_frames(self):
        service = RobotStereoDetectionService()
        service._obstacle_distance_m = 2.0
        service._frames["depth"] = b"old frame"
        service._last_frame_at = 123
        service.set_camera_source("d415")
        self.assertIsNone(service._obstacle_distance_m)
        self.assertIsNone(service._frames["depth"])
        self.assertIsNone(service._last_frame_at)
        with self.assertRaises(RobotStereoError):
            service.set_camera_source("unknown")

    def test_camera_source_api_validation_and_walking_guard(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        from fastapi.testclient import TestClient

        from backend.main import app
        service = RobotStereoDetectionService()
        previous = {}
        replacements = {
            "camera_start_lock": threading.Lock(),
            "robot_stereo_detection": service,
            "robot_auto_walk": SimpleNamespace(status=Mock(return_value={"running": False})),
        }
        for name, value in replacements.items():
            previous[name] = getattr(app.state, name, None)
            setattr(app.state, name, value)
        try:
            client = TestClient(app)
            response = client.post("/api/robot/stereo/camera-source", json={"source": "d415"})
            self.assertEqual(response.status_code, 200)
            self.assertEqual(response.json()["camera_source"], "d415")
            self.assertEqual(client.post("/api/robot/stereo/camera-source",
                                         json={"source": "bad"}).status_code, 422)
            replacements["robot_auto_walk"].status.return_value = {"running": True}
            self.assertEqual(client.post("/api/robot/stereo/camera-source",
                                         json={"source": "stereo"}).status_code, 409)
            self.assertEqual(service.camera_source, "d415")
        finally:
            for name, value in previous.items():
                if value is None:
                    delattr(app.state, name)
                else:
                    setattr(app.state, name, value)

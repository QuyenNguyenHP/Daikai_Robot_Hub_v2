"""ROS transport contracts without a camera, ROS imports or robot commands."""
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from backend.shared.camera.ros2_camera import (
    Ros2CameraError,
    Ros2CameraService,
    Ros2Capture,
)


class Ros2CameraTests(unittest.TestCase):
    def test_foxy_driver_uses_legacy_profile_arguments(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory)
            launch_file = prefix / 'share/realsense2_camera/launch/rs_launch.py'
            launch_file.parent.mkdir(parents=True)
            launch_file.write_text("configurable_parameters = ['rgb_camera.profile', 'depth_module.profile']")
            service = Ros2CameraService()
            try:
                with patch.dict('os.environ', {'R1_ROS_PREFIX': directory}), patch('backend.shared.camera.ros2_camera.ros_environment', return_value={'ROS_DISTRO': 'foxy'}), patch.object(service, '_launch') as launch:
                    service.start(profile='rgb_depth')
                    command = launch.call_args_list[0].args[1]
                    self.assertIn('rgb_camera.profile:=424x240x15', command)
                    self.assertIn('depth_module.profile:=480x270x15', command)
                    self.assertNotIn('camera_namespace:=/', command)
                    self.assertIn('enable_depth:=true', command)
                    self.assertIn('align_depth.enable:=true', command)
                    self.assertIn('pointcloud.enable:=false', command)
                    self.assertIn('enable_infra2:=false', command)
                    self.assertFalse(any('color_profile:=' in arg for arg in command))
            finally:
                service.shutdown()

    def test_rgb_live_does_not_flicker_with_slow_graph_updates(self):
        service = Ros2CameraService()
        service._external = True
        process = Mock()
        process.poll.return_value = None
        service._processes['bridge'] = process
        snapshots = {'status.json': {'updated_at': 100.0, 'color_received_at': 99.8},
                     'frame_status.json': {'captured_at': 100.0}}
        with patch.object(service, '_read_json', side_effect=lambda name: snapshots.get(name, {})):
            for now in (100.1, 100.3, 100.45, 100.6):
                snapshots['frame_status.json']['captured_at'] = now - 0.1
                with patch('backend.shared.camera.ros2_camera.time.monotonic', return_value=now):
                    self.assertTrue(service.status()['connected'])
            # Stop frames while graph heartbeats continue: must report waiting.
            snapshots['status.json']['updated_at'] = 101.2
            with patch('backend.shared.camera.ros2_camera.time.monotonic', return_value=101.2):
                self.assertFalse(service.status()['connected'])

    def test_camera_profiles_set_rate_and_depth_streams_together(self):
        for profile, fps, depth in [('rgb_depth', 15, 'true'), ('rgb_depth_30', 30, 'true'), ('hand_rgb', 30, 'false')]:
            service = Ros2CameraService()
            try:
                with patch('backend.shared.camera.ros2_camera.ros_environment', return_value={}), patch.object(service, '_launch') as launch:
                    service.start(profile=profile)
                    camera_command = launch.call_args_list[0].args[1]
                    self.assertEqual(launch.call_args_list[1].args[1][-2:], ['--bridge-hz', str(max(20, fps))])
                    for key in ('rgb_camera.color_profile', 'depth_module.depth_profile', 'depth_module.infra_profile'):
                        self.assertIn(key + ':=640x480x%d' % fps, camera_command)
                    for key in ('enable_depth', 'enable_infra1', 'enable_infra2', 'enable_sync', 'align_depth.enable', 'pointcloud.enable'):
                        self.assertIn(key + ':=' + depth, camera_command)
                    self.assertEqual(service.status()['depth_enabled'], depth == 'true')
            finally:
                service.shutdown()

    def test_external_camera_without_publisher_explains_recovery(self):
        service = Ros2CameraService()
        service._external = True
        process = Mock()
        process.poll.return_value = None
        service._processes['bridge'] = process
        with patch.object(service, '_read_json', return_value={'updated_at': time.monotonic(), 'streams': {}}):
            status = service.status()
            self.assertIn('no RGB publisher', status['error'])
            self.assertIsNone(status['color_age_seconds'])

    def test_native_color_and_metric_aligned_depth_use_camera_info(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'frame.npz'
            color = np.full((2, 3, 3), 150, np.uint8)
            depth = np.full((2, 3), 2.0, np.float32)
            now = time.monotonic()
            np.savez(path, sequence=1, captured_at=now, depth_captured_at=now,
                     color=color, depth=depth, k=np.array([[2, 0, 1], [0, 2, 1], [0, 0, 1]]))
            camera = Mock()
            camera.frame_path.return_value = path
            capture = Ros2Capture(camera)
            capture.start()
            image, valid, points = capture.read()
            np.testing.assert_array_equal(image, color)
            np.testing.assert_array_equal(valid, np.ones((2, 3)))
            np.testing.assert_allclose(points[1, 1], [0, 0, 2])
            np.testing.assert_allclose(points[0, 0], [-1, -1, 2])
            self.assertLess(time.time() - capture.last_source_wall_at, 0.4)
            capture.stop()
            capture.stop()
            camera.acquire.assert_called_once_with('vision')
            camera.release.assert_called_once_with('vision')

    def test_missing_depth_keeps_native_rgb_available(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'frame.npz'
            np.savez(path, sequence=1, captured_at=time.monotonic(), depth_captured_at=0,
                     color=np.full((2, 3, 3), 150, np.uint8), depth=np.empty((0, 0)), k=np.empty((0, 0)))
            camera = Mock()
            camera.frame_path.return_value = path
            image, valid, points = Ros2Capture(camera).read(need_depth=False)
            self.assertEqual(image.shape, (2, 3, 3))
            self.assertIsNone(valid)
            self.assertIsNone(points)

    def test_stale_depth_or_color_and_replayed_sequence_are_not_fresh(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'frame.npz'
            camera = Mock()
            camera.frame_path.return_value = path
            for color_age, depth_age, sequence_seen in [(1, 0, False), (0, 1, False), (0, 0, True)]:
                now = time.monotonic()
                np.savez(path, sequence=1, captured_at=now - color_age, depth_captured_at=now - depth_age,
                         color=np.zeros((2, 3, 3), np.uint8), depth=np.ones((2, 3)), k=np.eye(3))
                capture = Ros2Capture(camera)
                if sequence_seen:
                    capture.sequence = 1
                with self.subTest(color_age=color_age, depth_age=depth_age, replay=sequence_seen):
                    with self.assertRaises(TimeoutError):
                        capture.read()

    def test_stop_guard_and_process_reuse(self):
        service = Ros2CameraService()
        process = Mock()
        process.poll.return_value = None
        service._external = True
        service._processes['bridge'] = process
        with patch.object(service, '_launch') as launch:
            service.start(external=True)
            service.acquire('vision')
            with self.assertRaises(Ros2CameraError):
                service.stop()
            launch.assert_not_called()
        service.release('vision')
        with patch.object(service, '_stop_processes') as stop:
            service.stop()
            stop.assert_called_once()

    def test_atomic_status_freshness_and_failed_process_detection(self):
        service = Ros2CameraService()
        service._directory = tempfile.TemporaryDirectory()
        process = Mock()
        process.poll.return_value = None
        service._processes['bridge'] = process
        service._external = True
        try:
            path = Path(service._directory.name) / 'status.json'
            now = time.monotonic()
            path.write_text(json.dumps({'updated_at': now, 'color_received_at': now}))
            self.assertTrue(service.status()['connected'])
            with patch('backend.shared.camera.ros2_camera.time.monotonic', return_value=now + 2):
                self.assertFalse(service.status()['connected'])
            process.poll.return_value = 1
            self.assertFalse(service.status()['running'])
            self.assertIn('bridge exited', service.status()['error'])
        finally:
            service._directory.cleanup()


class RosPrefixTests(unittest.TestCase):
    def test_prefix_prefers_explicit_settings_then_installed_ros2(self):
        from pathlib import Path
        from unittest.mock import patch

        from backend.infrastructure.ros2.runtime import ros_prefix
        self.assertEqual(ros_prefix({'R1_ROS_PREFIX': '/x/ros', 'ROS_DISTRO': 'foxy'}), Path('/x/ros'))
        self.assertEqual(ros_prefix({'ROS_DISTRO': 'humble'}), Path('/opt/ros/humble'))
        installed = {'/opt/ros/foxy/share/rclpy'}   # Jetson: foxy (+ ROS1 noetic, ignored)
        with patch('pathlib.Path.is_dir', lambda self: str(self) in installed):
            self.assertEqual(ros_prefix({}), Path('/opt/ros/foxy'))
        with patch('pathlib.Path.is_dir', lambda self: False):
            self.assertEqual(ros_prefix({}), Path('/opt/ros/jazzy'))

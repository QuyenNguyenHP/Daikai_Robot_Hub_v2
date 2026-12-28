"""Motion ownership between navigation and other commands; all services mocked."""
import threading
import unittest
from contextlib import contextmanager
from unittest.mock import Mock

from fastapi.testclient import TestClient

from backend.main import app


@contextmanager
def state(**values):
    previous = {key: getattr(app.state, key, None) for key in values}
    try:
        for key, value in values.items():
            setattr(app.state, key, value)
        yield
    finally:
        for key, value in previous.items():
            if value is None:
                delattr(app.state, key)
            else:
                setattr(app.state, key, value)


class Ros2ApiTests(unittest.TestCase):
    def services(self, navigating=False):
        navigation, camera, lidar, controller, teleop, development = [Mock() for _ in range(6)]
        navigation.status.return_value = {'running': navigating}
        camera.status.return_value = {'running': True, 'connected': True}
        teleop.status.return_value = {'running': False}
        controller.status.return_value = {'busy': False, 'polishing_active': False}
        lidar.depth.calibrate.return_value = {'height_m': 1.3}
        lidar.depth.set_forward.return_value = {'forward_m': 0.1}
        development.switcher = None
        return {'robot_navigation': navigation, 'ros2_camera': camera, 'robot_control': controller,
                'ros2_lidar': lidar, 'robot_teleoperation': teleop, 'robot_development': development,
                'motion_start_lock': threading.Lock(), 'camera_start_lock': threading.Lock()}

    def test_other_command_sources_cannot_start_during_navigation(self):
        services = self.services(navigating=True)
        with state(**services):
            client = TestClient(app)
            for path, body in [('/api/robot/teleoperation/start', {}),
                               ('/api/robot/arm-actions/execute', {'action_id': 26}),
                               ('/api/robot/manual-arm', {'action': 'apply'}),
                               ('/api/robot/control', {'action': 'forward'}),
                               ('/api/development/control', {'action': 'r1_control'}),
                               ('/api/robot/ros2/stop', {}),
                               ('/api/robot/lidar/stop', {})]:
                with self.subTest(path=path):
                    self.assertEqual(client.post(path, json=body).status_code, 409)
            services['robot_teleoperation'].start.assert_not_called()
            services['robot_control'].execute.assert_not_called()
            services['robot_control'].execute_arm_action.assert_not_called()
            services['robot_control'].manual_arm.assert_not_called()
            services['robot_development'].execute.assert_not_called()
            services['ros2_camera'].stop.assert_not_called()

    def test_manual_stop_ends_navigation(self):
        services = self.services(navigating=True)
        with state(**services):
            result = TestClient(app).post('/api/robot/control', json={'action': 'stop'})
            self.assertEqual(result.status_code, 200)
            self.assertTrue(result.json()['stop_requested'])
            services['robot_navigation'].stop.assert_called_once()
            services['robot_control'].execute.assert_not_called()

    def test_navigation_stop_is_available_without_the_start_lock(self):
        services = self.services(navigating=True)
        services['robot_navigation'].stop.return_value = {'stop_requested': True}
        with state(**services), services['motion_start_lock']:
            self.assertEqual(TestClient(app).post('/api/robot/navigation/stop').status_code, 200)
            services['robot_navigation'].stop.assert_called_once()

    def test_depth_mount_changes_are_refused_while_navigating(self):
        for navigating, code in ((True, 409), (False, 200)):
            services = self.services(navigating)
            with state(**services):
                client = TestClient(app)
                self.assertEqual(client.post('/api/robot/navigation/depth/calibrate').status_code, code)
                self.assertEqual(client.post('/api/robot/navigation/depth/mount', json={'forward_m': 0.1}).status_code, code)
                self.assertEqual(client.post('/api/robot/navigation/depth/mount', json={'forward_m': 3}).status_code, 422)
            self.assertEqual(services['ros2_lidar'].depth.calibrate.call_count, 0 if navigating else 1)

    def test_readonly_status_never_starts_nodes_or_robot_commands(self):
        services = self.services()
        with state(**services):
            client = TestClient(app)
            for _ in range(20):
                self.assertEqual(client.get('/api/robot/ros2/status').status_code, 200)
            services['ros2_camera'].start.assert_not_called()
            services['robot_navigation'].start.assert_not_called()
            services['robot_control'].execute.assert_not_called()


if __name__ == '__main__':
    unittest.main()

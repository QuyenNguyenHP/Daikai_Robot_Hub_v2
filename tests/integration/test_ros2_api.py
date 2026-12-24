"""API defaults, motion ownership and nonblocking guards; all services mocked."""
import threading
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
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
    def test_hand_enable_starts_recognition_and_hardware_together(self):
        services = self.services()
        with state(**services):
            response = TestClient(app).post('/api/robot/hand-control/enable', json={})
            self.assertEqual(response.status_code, 200)
            services['robot_control'].confirm_hand_control_mode.assert_called_once()
            services['ros2_camera'].start_gesture.assert_called_once()
            services['robot_gesture'].start.assert_called_once_with(dry_run=False, required_fsm_id=811, linear_speed=0.4, turn_speed=0.4)

    def test_hand_enable_rejects_camera_off_or_wrong_live_fsm(self):
        from backend.shared.control.service import RobotControlStateError
        for camera_off in (True, False):
            services = self.services()
            if camera_off:
                services['ros2_camera'].status.return_value = {'connected': False}
            else:
                services['robot_control'].confirm_hand_control_mode.side_effect = RobotControlStateError('FSM 816')
            with state(**services):
                self.assertEqual(TestClient(app).post('/api/robot/hand-control/enable', json={}).status_code, 409)
                services['ros2_camera'].start_gesture.assert_not_called()
                services['robot_gesture'].start.assert_not_called()

    def test_hand_enable_cleans_up_recognition_after_start_failure(self):
        from backend.features.robot_navigation.gesture import GestureControlError
        services = self.services()
        services['robot_gesture'].start.side_effect = GestureControlError('Camera became stale')
        with state(**services):
            self.assertEqual(TestClient(app).post('/api/robot/hand-control/enable', json={}).status_code, 409)
            services['ros2_camera'].stop_gesture.assert_called_once()

    def services(self, gesture_running=False):
        gesture, camera, controller, walk, teleop, development = [Mock() for _ in range(6)]
        gesture.status.return_value = {'running': gesture_running}
        gesture.start.return_value = {'running': True, 'dry_run': True, 'lease_token': 'test-lease-token-12345'}
        gesture.stop.return_value = {'running': True, 'stop_requested': True}
        camera.status.return_value = {'running': True, 'connected': True}
        camera.gesture.return_value = {}
        walk.status.return_value = teleop.status.return_value = {'running': False}
        controller.status.return_value = {'busy': False, 'polishing_active': False}
        development.switcher = None
        return {'robot_gesture': gesture, 'ros2_camera': camera, 'robot_control': controller,
                'robot_auto_walk': walk, 'robot_teleoperation': teleop, 'robot_development': development,
                'motion_start_lock': threading.Lock(), 'camera_start_lock': threading.Lock()}

    def test_empty_start_defaults_to_dry_run_and_validates_speed(self):
        services = self.services()
        with state(**services):
            client = TestClient(app)
            self.assertEqual(client.post('/api/robot/gesture-control/start', json={}).status_code, 200)
            services['robot_gesture'].start.assert_called_once_with(dry_run=True, linear_speed=0.2, turn_speed=0.4)
            self.assertEqual(client.post('/api/robot/gesture-control/start', json={'linear_speed': 9}).status_code, 422)
            services['robot_control'].execute.assert_not_called()

    def test_start_rejected_when_walking_or_teleoperating(self):
        for key in ('robot_auto_walk', 'robot_teleoperation'):
            services = self.services()
            services[key].status.return_value = {'running': True}
            with state(**services):
                self.assertEqual(TestClient(app).post('/api/robot/gesture-control/start', json={}).status_code, 409)
                services['robot_gesture'].start.assert_not_called()

    def test_motion_start_contention_is_rejected_without_queueing(self):
        services = self.services()
        with state(**services), services['motion_start_lock']:
            self.assertEqual(TestClient(app).post('/api/robot/gesture-control/start', json={}).status_code, 409)
            services['robot_gesture'].start.assert_not_called()

    def test_other_command_sources_cannot_start_during_gesture_control(self):
        services = self.services(gesture_running=True)
        with state(**services):
            client = TestClient(app)
            for path, body in [('/api/robot/auto-walk/start', {}),
                               ('/api/robot/teleoperation/start', {}),
                               ('/api/robot/arm-actions/execute', {'action_id': 26}),
                               ('/api/robot/control', {'action': 'forward'}),
                               ('/api/development/control', {'action': 'r1_control'})]:
                with self.subTest(path=path):
                    self.assertEqual(client.post(path, json=body).status_code, 409)
            services['robot_auto_walk'].start.assert_not_called()
            services['robot_teleoperation'].start.assert_not_called()
            services['robot_control'].execute.assert_not_called()
            services['robot_control'].execute_arm_action.assert_not_called()
            services['robot_development'].execute.assert_not_called()

    def test_stop_is_available_without_waiting_for_start_lock(self):
        services = self.services(gesture_running=True)
        with state(**services), services['motion_start_lock']:
            result = TestClient(app).post('/api/robot/gesture-control/stop')
            self.assertEqual(result.status_code, 200)
            self.assertTrue(result.json()['stop_requested'])
            services['robot_gesture'].stop.assert_called_once()

    def test_manual_stop_requests_gesture_cancellation(self):
        services = self.services(gesture_running=True)
        with state(**services):
            result = TestClient(app).post('/api/robot/control', json={'action': 'stop'})
            self.assertEqual(result.status_code, 200)
            services['robot_gesture'].stop.assert_called_once()
            services['robot_control'].execute.assert_not_called()

    def test_local_lowlevel_controller_blocks_hardware_gesture_start(self):
        services = self.services()
        services['robot_development'].switcher = SimpleNamespace(process=object(), return_pending=False)
        with state(**services):
            result = TestClient(app).post('/api/robot/gesture-control/start', json={'dry_run': False})
            self.assertEqual(result.status_code, 409)
            services['robot_gesture'].start.assert_not_called()

    def test_readonly_status_never_starts_nodes_or_robot_commands(self):
        services = self.services()
        with state(**services):
            client = TestClient(app)
            for _ in range(20):
                self.assertEqual(client.get('/api/robot/ros2/status').status_code, 200)
            services['ros2_camera'].start.assert_not_called()
            services['ros2_camera'].start_gesture.assert_not_called()
            services['robot_gesture'].start.assert_not_called()
            services['robot_control'].execute.assert_not_called()

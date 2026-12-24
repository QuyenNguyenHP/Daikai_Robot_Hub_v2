"""Fail-closed gesture decisions and lease behavior. No physical commands."""
import threading
import time
import unittest
from unittest.mock import Mock, patch

from backend.features.robot_navigation.gesture import (
    ZERO,
    GestureControlError,
    GesturePolicy,
    RobotGestureService,
)
from backend.shared.control.service import RobotControlError, RobotControlService
from backend.shared.vision.gesture_landmarks import index_points_down


def payload(label='Open_Palm', source=100.0, received=10.0):
    sec = int(source)
    return {'header': {'stamp': {'sec': sec, 'nanosec': round((source - sec) * 1e9)}},
            'received_at': received, 'status': 'TRACKING',
            'hands': [{'gesture': label, 'score': 0.9}]}


class GestureTests(unittest.TestCase):
    def test_saved_direction_survives_fresh_no_hand_until_stop(self):
        for stop in ('Closed_Fist', 'Thumb_Up'):
            with self.subTest(stop=stop):
                policy = GesturePolicy(linear_speed=0.4)

                def frame(source, label=None):
                    value = payload(label, source, source)
                    if label is None:
                        value.update(status='NO_HAND', hands=[])
                    return policy.update(value, now=source, wall_now=source)

                self.assertEqual(frame(100.0), ZERO)
                self.assertEqual(frame(100.1, 'Open_Palm'), (0.4, 0.0, 0.0))
                for index in range(20):
                    self.assertEqual(frame(100.5 + index * 0.1), (0.4, 0.0, 0.0))
                self.assertEqual(frame(103.0, stop), ZERO)
                self.assertEqual(frame(103.1), ZERO)

    def test_stale_no_hand_clears_saved_direction(self):
        policy = GesturePolicy()
        self.assertGreater(policy.update(payload(), now=10, wall_now=100)[0], 0)
        no_hand = payload(source=100.4, received=10.4)
        no_hand.update(status='NO_HAND', hands=[])
        self.assertGreater(policy.update(no_hand, now=10.4, wall_now=100.4)[0], 0)
        self.assertEqual(policy.update(no_hand, now=10.9, wall_now=100.9), ZERO)
        fresh = payload(source=101, received=11)
        fresh.update(status='NO_HAND', hands=[])
        self.assertEqual(policy.update(fresh, now=11, wall_now=101), ZERO)

    def test_hand_mode_confirmation_never_uses_cached_fsm(self):
        service = RobotControlService(network_interface='test')
        service._last_fsm_id = 811
        service._mode_fsm_id = Mock(return_value=816)
        with self.assertRaises(RobotControlError):
            service.confirm_hand_control_mode()
        service._mode_fsm_id.return_value = 811
        for _ in range(105):
            service.confirm_hand_control_mode()
        self.assertEqual(service._mode_fsm_id.call_count, 106)
        self.assertFalse(service._lock.locked())

    def test_strict_hand_stream_rejects_816_before_nonzero_velocity(self):
        service = RobotControlService(network_interface='test')
        service._last_fsm_id = 816
        client = Mock()
        client.SetVelocity.return_value = 0
        with patch.object(service, '_client_instance', return_value=client), patch.object(service, '_require_arm_ready'), patch.object(service, '_require_locomotion'):
            with self.assertRaises(RobotControlError):
                service.stream_velocity(lambda dt: (0.2, 0, 0), stop_event=threading.Event(), required_fsm_id=811)
        client.SetVelocity.assert_called_once_with(0.0, 0.0, 0.0, 1.0)

    def test_first_valid_frame_sets_each_direction(self):
        for label in ('Thumb_Down', 'Pointing_Down'):
            with self.subTest(label=label):
                policy = GesturePolicy(linear_speed=0.4)
                self.assertEqual(policy.update(payload(), now=10, wall_now=100), (0.4, 0, 0))
                reverse = payload(label, source=100.05, received=10.05)
                self.assertEqual(policy.update(reverse, now=10.05, wall_now=100.05), (-0.4, 0, 0))
                blank = payload(source=100.1, received=10.1)
                blank.update(status='NO_HAND', hands=[])
                self.assertEqual(policy.update(blank, now=10.1, wall_now=100.1), (-0.4, 0, 0))

    def test_same_frame_cannot_rearm_after_recognition_stops(self):
        policy = GesturePolicy()
        frame = payload()
        self.assertGreater(policy.update(frame, now=10, wall_now=100)[0], 0)
        error = dict(frame, status='ERROR', hands=[])
        self.assertEqual(policy.update(error, now=10, wall_now=100), ZERO)
        self.assertEqual(policy.update(frame, now=10, wall_now=100), ZERO)

    def test_closed_fist_in_either_hand_immediately_stops(self):
        for reverse in (False, True):
            policy = GesturePolicy()
            self.assertGreater(policy.update(payload(), now=10, wall_now=100)[0], 0)
            value = payload(source=100.4, received=10.4)
            value['hands'].append({'gesture': 'Closed_Fist', 'score': 0.9})
            if reverse:
                value['hands'].reverse()
            self.assertEqual(policy.update(value, now=10.4, wall_now=100.4), ZERO)
            blank = payload(source=100.5, received=10.5)
            blank.update(status='NO_HAND', hands=[])
            self.assertEqual(policy.update(blank, now=10.5, wall_now=100.5), ZERO)

    def test_invalid_missing_stale_future_reordered_and_conflicting_data_stop(self):
        cases = [{}, payload(source=99), payload(source=101), payload(received=8),
                 payload('Victory'), payload('None')]
        bad = payload()
        bad['hands'].append({'gesture': 'Thumb_Down', 'score': 0.9})
        cases.append(bad)
        bad = payload()
        bad['hands'][0]['score'] = float('nan')
        cases.append(bad)
        bad = payload()
        bad['status'] = 'STALE_CAMERA'
        cases.append(bad)
        for value in cases:
            with self.subTest(value=value):
                policy = GesturePolicy()
                self.assertEqual(policy.update(value, now=10, wall_now=100), ZERO)
        policy = GesturePolicy()
        policy.update(payload(source=100.2), now=10, wall_now=100.2)
        self.assertEqual(policy.update(payload(source=100.1), now=10, wall_now=100.2), ZERO)

    def test_prearm_frames_cannot_authorize_movement(self):
        policy = GesturePolicy(armed_at=100.0)
        self.assertEqual(policy.update(payload(), now=10, wall_now=100), ZERO)
        self.assertIsNone(policy.active_gesture)

    def test_expired_lease_cannot_be_renewed(self):
        service = RobotGestureService(Mock(), Mock())
        service._token = 'token'
        service._lease_at = time.monotonic() - 3
        with self.assertRaises(GestureControlError):
            service.heartbeat('token')
        self.assertTrue(service._stop.is_set())

    def test_dry_run_never_calls_sdk_and_expired_browser_ends_session(self):
        camera, controller = Mock(), Mock()
        camera.status.return_value = {'running': True, 'connected': True, 'gesture_running': True}
        camera.gesture.return_value = {}
        service = RobotGestureService(camera, controller)
        reply = service.start(dry_run=True)
        try:
            self.assertIn('lease_token', reply)
            service.heartbeat(reply['lease_token'])
            with service._lock:
                service._lease_at = time.monotonic() - 3
            service._thread.join(1)
            self.assertFalse(service.status()['running'])
            self.assertIn('expired', service.status()['state'])
            controller.stream_velocity.assert_not_called()
            camera.release.assert_called_once_with('gesture_motion')
        finally:
            service.shutdown()

    def test_rpc_error_latches_fault_without_restarting_stream(self):
        camera, controller = Mock(), Mock(network_interface='test')
        camera.status.return_value = {'running': True, 'connected': True, 'gesture_running': True}
        controller.stream_velocity.side_effect = RobotControlError('3104 unknown outcome')
        service = RobotGestureService(camera, controller)
        service.start(dry_run=False)
        service._thread.join(1)
        self.assertIn('3104', service.status()['error'])
        controller.stream_velocity.assert_called_once()
        self.assertFalse(service.status()['running'])

    def test_periodic_live_fsm_failure_sends_final_zero_and_no_motion_retry(self):
        service = RobotControlService(network_interface='test')
        client = Mock()
        client.SetVelocity.return_value = 0
        event = threading.Event()
        clock = [0.0]
        event.wait = lambda delay: clock.__setitem__(0, clock[0] + 0.6)
        with patch.object(service, '_client_instance', return_value=client), \
             patch.object(service, '_require_arm_ready'), \
             patch.object(service, '_require_locomotion', side_effect=[None, RobotControlError('FSM timeout')]) as check, \
             patch('backend.shared.control.service.time.monotonic', side_effect=lambda: clock[0]):
            with self.assertRaises(RobotControlError):
                service.stream_velocity(lambda dt: (0.2, 0, 0), stop_event=event, recheck_locomotion=True)
        self.assertEqual(check.call_count, 2)
        self.assertEqual(client.SetVelocity.call_args.args[:3], ZERO)
        self.assertFalse(service.status()['busy'])


class GestureLandmarkTests(unittest.TestCase):
    def test_pointing_down_with_folded_fingers(self):
        points = [{'x': 0.5, 'y': 0.35} for _ in range(21)]
        for joint, x, y in (
            (5, 0.6, 0.5), (6, 0.6, 0.57), (7, 0.6, 0.63), (8, 0.6, 0.68),
            (10, 0.55, 0.59), (12, 0.55, 0.48), (14, 0.49, 0.57),
            (16, 0.49, 0.48), (17, 0.45, 0.5), (18, 0.45, 0.56), (20, 0.45, 0.48),
        ):
            points[joint] = {'x': x, 'y': y}
        self.assertTrue(index_points_down(points, 640, 480))
        self.assertFalse(index_points_down([dict(point, y=1 - point['y']) for point in points], 640, 480))
        extended = list(points)
        extended[12] = {'x': 0.55, 'y': 0.68}
        self.assertFalse(index_points_down(extended, 640, 480))
        bent = list(points)
        bent[8] = {'x': 0.6, 'y': 0.55}
        self.assertFalse(index_points_down(bent, 640, 480))

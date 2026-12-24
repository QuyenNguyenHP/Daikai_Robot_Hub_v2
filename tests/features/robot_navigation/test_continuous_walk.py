import threading
import unittest
from unittest.mock import Mock, patch

from backend.features.robot_navigation.auto_walk import RobotAutoWalkService
from backend.shared.control.service import RobotControlError, RobotControlService


class ContinuousWalkTests(unittest.TestCase):
    def test_command_horizon_bridges_rpc_latency_and_zero_overrides_it(self):
        service = RobotControlService(network_interface='test')
        client = Mock()
        event = threading.Event()
        clock = [0.0]
        sent = []
        def send(*args):
            sent.append((clock[0], args))
            clock[0] += 0.3  # RPC latency exceeds the previous 0.25 s horizon.
            return 0
        client.SetVelocity.side_effect = send
        event.wait = lambda delay: clock.__setitem__(0, clock[0] + delay)
        targets = iter([(0.3, 0, 0)] * 3 + [(0, 0, 0), None])
        with patch.object(service, '_client_instance', return_value=client), \
             patch.object(service, '_require_arm_ready'), \
             patch.object(service, '_require_locomotion'), \
             patch('backend.shared.control.service.time.monotonic', side_effect=lambda: clock[0]):
            service.stream_velocity(lambda dt: next(targets), stop_event=event)
        self.assertAlmostEqual(sent[0][1][0], 0.03)
        for index in range(1, 4):
            self.assertLess(sent[index][0], sent[index - 1][0] + sent[index - 1][1][3])
        self.assertEqual(sent[3][1][:3], (0, 0, 0))
        self.assertEqual(sent[-1][1][:3], (0, 0, 0))

    def test_forward_budget_completes_without_per_step_stop(self):
        detector, controller = Mock(), Mock()
        frame = dict(frame_sequence=0, depth_frame_sequence=0, connected=True,
                     last_frame_age_seconds=0, obstacle_distance_m=2.0)
        detector.status.side_effect = lambda: dict(frame)
        walk = RobotAutoWalkService(detector, controller)
        walk._settings['forward_steps'] = 1
        def stream(target, *, stop_event):
            for sequence in range(1, 5):
                frame.update(frame_sequence=sequence, depth_frame_sequence=sequence)
                self.assertGreater(target(0.25)[0], 0)
            self.assertIsNone(target(0.25))
        controller.stream_velocity.side_effect = stream
        walk._run()
        self.assertEqual(walk.status()['event']['type'], 'complete')
        controller.stream_velocity.assert_called_once()
        controller.execute_velocity.assert_not_called()

    def test_refreshes_without_zero_between_updates_and_stops_at_end(self):
        service = RobotControlService(network_interface='test')
        client = Mock()
        client.SetVelocity.return_value = 0
        event = threading.Event()
        clock = [0.0]
        event.wait = lambda delay: clock.__setitem__(0, clock[0] + delay)
        targets = iter([(0.3, 0, 0)] * 10 + [None])
        with patch.object(service, '_client_instance', return_value=client), \
             patch.object(service, '_require_arm_ready'), \
             patch.object(service, '_require_locomotion'), \
             patch('backend.shared.control.service.time.monotonic', side_effect=lambda: clock[0]):
            service.stream_velocity(lambda dt: next(targets), stop_event=event)
        velocities = [c.args for c in client.SetVelocity.call_args_list]
        self.assertEqual(len(velocities), 11)
        self.assertTrue(all(v[0] > 0 and v[3] == 1.0 for v in velocities[:-1]))
        self.assertGreater(velocities[-2][0], velocities[0][0])
        self.assertEqual(velocities[-1][:3], (0, 0, 0))
        self.assertFalse(service.status()['busy'])

    def test_cancellation_and_failure_always_send_final_zero(self):
        for fail in (False, True):
            service = RobotControlService(network_interface='test')
            client = Mock()
            event = threading.Event()
            def send(*args):
                if args[0]:
                    if fail:
                        raise RuntimeError('transport failure')
                    event.set()
                return 0
            client.SetVelocity.side_effect = send
            with patch.object(service, '_client_instance', return_value=client), \
                 patch.object(service, '_require_arm_ready'), \
                 patch.object(service, '_require_locomotion'):
                if fail:
                    with self.assertRaises(RobotControlError):
                        service.stream_velocity(lambda dt: (0.2, 0, 0), stop_event=event)
                else:
                    service.stream_velocity(lambda dt: (0.2, 0, 0), stop_event=event)
            self.assertEqual(client.SetVelocity.call_args.args[:3], (0, 0, 0))
            self.assertFalse(service.status()['busy'])

    def test_live_depth_obstacle_invalid_and_stale_frames(self):
        detector, controller = Mock(), Mock()
        frame = dict(frame_sequence=0, depth_frame_sequence=0, connected=True,
                     last_frame_age_seconds=0, obstacle_distance_m=2.0)
        detector.status.side_effect = lambda: dict(frame)
        walk = RobotAutoWalkService(detector, controller)
        results = []
        def stream(target, *, stop_event):
            for sequence, distance, age in [(1, 2.0, 0), (2, 2.0, 0),
                                             (3, 0.2, 0), (4, None, 0),
                                             (5, 2.0, 1), (6, 2.0, 0)]:
                frame.update(frame_sequence=sequence, depth_frame_sequence=sequence,
                             obstacle_distance_m=distance, last_frame_age_seconds=age)
                results.append(target(0.05))
            stop_event.set()
        controller.stream_velocity.side_effect = stream
        walk._run()
        self.assertGreater(results[0][0], 0)  # first fresh frame, no 8-frame gate
        self.assertEqual(results[0], results[1])
        self.assertEqual(results[2][0], 0)
        self.assertLess(results[2][2], 0)
        self.assertEqual(results[3], (0, 0, 0))
        self.assertEqual(results[4], (0, 0, 0))
        self.assertGreater(results[5][0], 0)
        detector.release_depth_consumer.assert_called_once_with('autonomous_walk')

    def test_frozen_sequence_stops_even_when_reported_age_is_zero(self):
        detector, controller = Mock(), Mock()
        frame = dict(frame_sequence=0, depth_frame_sequence=0, connected=True,
                     last_frame_age_seconds=0, obstacle_distance_m=2.0)
        detector.status.side_effect = lambda: dict(frame)
        walk = RobotAutoWalkService(detector, controller)
        clock = [0.0]
        def stream(target, *, stop_event):
            frame.update(frame_sequence=1, depth_frame_sequence=1)
            self.assertGreater(target(0)[0], 0)
            clock[0] = 0.6
            self.assertEqual(target(0.05), (0, 0, 0))
            stop_event.set()
        controller.stream_velocity.side_effect = stream
        with patch('backend.features.robot_navigation.auto_walk.time.monotonic', side_effect=lambda: clock[0]):
            walk._run()

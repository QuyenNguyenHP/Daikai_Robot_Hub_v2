"""Shared velocity stream used by navigation. Mocked clients, no robot motion."""
import threading
import unittest
from unittest.mock import Mock, patch

from backend.shared.control.service import RobotControlError, RobotControlService


class StreamVelocityTests(unittest.TestCase):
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
        self.assertEqual(client.SetVelocity.call_args.args[:3], (0.0, 0.0, 0.0))
        self.assertFalse(service.status()['busy'])


if __name__ == '__main__':
    unittest.main()

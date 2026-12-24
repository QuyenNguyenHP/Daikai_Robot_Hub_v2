import concurrent.futures
import threading
import unittest
from unittest.mock import Mock

from backend.shared.control.service import (
    RobotControlBusyError,
    RobotControlError,
    RobotControlService,
)


class PollPriorityTests(unittest.TestCase):
    def test_zero_torque_does_not_wait_for_poll_or_get_overwritten(self):
        service = RobotControlService('test')
        client = Mock()
        client.SetFsmId.return_value = 0
        service._client = client
        entered, release = threading.Event(), threading.Event()

        def read():
            entered.set()
            if not release.wait(2):
                raise RuntimeError('test timeout')
            return 4

        service._mode_fsm_id = Mock(side_effect=read)
        with concurrent.futures.ThreadPoolExecutor() as pool:
            poll = pool.submit(service.mode)
            self.assertTrue(entered.wait(1))
            self.assertFalse(service.status()['busy'])
            try:
                command = pool.submit(service.execute, 'zero_torque')
                self.assertTrue(command.result(1)['ok'])
                client.SetFsmId.assert_called_once_with(0)
                self.assertEqual(service.status()['last_fsm_id'], 0)
            finally:
                release.set()
            old_poll = poll.result(2)
            self.assertTrue(old_poll['stale'])
            self.assertEqual(old_poll['fsm_id'], 0)
            self.assertEqual(service.status()['last_fsm_id'], 0)
        client.SetFsmId.assert_called_once_with(0)
        self.assertFalse(service._lock.locked())
        self.assertFalse(service._command_gate.locked())

    def test_real_command_lock_is_not_queued(self):
        service = RobotControlService('test')
        with service._lock:
            with self.assertRaises(RobotControlBusyError):
                service.execute('zero_torque')
        self.assertFalse(service._command_gate.locked())

    def test_recent_confirmation_shared_and_expired(self):
        from unittest.mock import patch
        service = RobotControlService('test')
        service._client = Mock()
        service._mode_fsm_id = Mock(return_value=0)
        with patch('backend.shared.control.service.time.monotonic', return_value=10):
            self.assertFalse(service.mode()['stale'])
            self.assertFalse(service.mode()['stale'])
        service._mode_fsm_id.assert_called_once()
        service._mode_fsm_id.side_effect = RobotControlError('timeout')
        with patch('backend.shared.control.service.time.monotonic', return_value=13):
            with self.assertRaises(RobotControlError):
                service.mode()
        service._set_fsm_state(4)
        self.assertIsNone(service._mode_confirmed_at)

    def test_poll_error_releases_locks(self):
        service = RobotControlService('test')
        service._client = Mock()
        service._mode_fsm_id = Mock(side_effect=RobotControlError('timeout'))
        with self.assertRaises(RobotControlError):
            service.mode()
        self.assertFalse(service._lock.locked())
        self.assertFalse(service._mode_poll_lock.locked())
        self.assertFalse(service._mode_query_active.is_set())


if __name__ == '__main__':
    unittest.main()

import concurrent.futures
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from backend.shared.control.service import RobotControlError, RobotControlService


class ReadIsolationTests(unittest.TestCase):
    def test_discovery_wait_does_not_block_operator_command(self):
        service = RobotControlService('test')
        entered, release = threading.Event(), threading.Event()
        arm, loco = Mock(), Mock()
        loco.SetFsmId.return_value = 0
        service._client = loco
        service._create_arm_client = Mock(return_value=arm)

        def actions():
            entered.set()
            self.assertTrue(release.wait(2))
            return 0, {'actions': [{'id': 7, 'name': 'wave'}]}

        arm.GetActionList.side_effect = actions
        with concurrent.futures.ThreadPoolExecutor() as pool:
            read = pool.submit(service.available_arm_actions)
            try:
                self.assertTrue(entered.wait(1))
                self.assertFalse(service.status()['busy'])
                self.assertTrue(service.execute('zero_torque')['ok'])
                loco.SetFsmId.assert_called_once_with(0)
                service.available_arm_actions()  # Coalesce another reader.
                arm.GetActionList.assert_called_once()
            finally:
                release.set()
            self.assertEqual(read.result(2)['arm_actions'], [{'id': 7, 'name': 'wave'}])
        service.available_arm_actions()  # Cached discovery does not issue RPC.
        arm.GetActionList.assert_called_once()

    def test_live_fsm_uses_read_client_and_timeout_never_sends_motion(self):
        service = RobotControlService('test')
        write, read = Mock(), Mock()
        service._client = write
        service._create_loco_client = Mock(return_value=read)
        read._Call.return_value = (0, '{"data":811}')
        api = SimpleNamespace(ROBOT_API_ID_LOCO_GET_FSM_ID=7001)
        with patch.dict('sys.modules', {'unitree_sdk2py.r1.loco.r1_loco_api': api}):
            service._require_locomotion(write)
            read._Call.assert_called_once_with(7001, '{}')
            write._Call.assert_not_called()
            read._Call.return_value = (3104, None)
            with self.assertRaises(RobotControlError):
                service.execute('forward')
        write.SetVelocity.assert_not_called()
        self.assertFalse(service.status()['busy'])
        service._create_loco_client.assert_called_once()


if __name__ == '__main__':
    unittest.main()

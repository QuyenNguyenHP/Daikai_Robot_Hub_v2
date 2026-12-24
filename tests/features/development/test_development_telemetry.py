import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from backend.features.development.service import DevelopmentService


class DevelopmentTelemetryTests(unittest.TestCase):
    def test_handover_observers_use_latest_sample_not_per_packet_callbacks(self):
        initialize, factory = Mock(), Mock()
        state_type, command_type = object(), object()
        modules = {
            'unitree_sdk2py.core.channel': SimpleNamespace(ChannelFactoryInitialize=initialize),
            'unitree_sdk2py.comm.motion_switcher.motion_switcher_client': SimpleNamespace(MotionSwitcherClient=Mock()),
            'unitree_sdk2py.idl.unitree_hg.msg.dds_': SimpleNamespace(LowState_=state_type, LowCmd_=command_type),
        }
        with patch.dict('sys.modules', modules), \
             patch('backend.features.development.service.LatestTelemetrySubscriber', factory), \
             patch('backend.features.development.service.time.sleep'):
            service = DevelopmentService(firmware_mode=Mock())
            service.interface = 'test'
            service._init()
            self.assertEqual(factory.call_count, 2)
            self.assertEqual(factory.call_args_list[0].args, ('rt/lowstate', state_type))
            self.assertEqual(factory.call_args_list[1].args, ('rt/lowcmd', command_type))
            self.assertEqual(factory.call_args_list[0].kwargs, {'interval': .05})
            service._init()
            self.assertEqual(factory.call_count, 2)
            service.shutdown()
            self.assertEqual(service.subscribers, [])

    def test_shutdown_closes_observers_even_when_handover_fails(self):
        service = DevelopmentService(firmware_mode=Mock())
        first, second = Mock(), Mock()
        service.subscribers = [first, second]
        service.switcher = SimpleNamespace(process=object(), return_pending=False)
        service.execute = Mock(side_effect=RuntimeError('handover not permitted'))
        with self.assertRaises(RuntimeError):
            service.shutdown()
        first.Close.assert_called_once()
        second.Close.assert_called_once()


if __name__ == '__main__':
    unittest.main()

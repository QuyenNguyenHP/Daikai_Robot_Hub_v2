import io
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from backend.features.development.service import DevelopmentService


class DevelopmentTests(unittest.TestCase):
    def service(self, state='Velocity', mode=''):
        service = DevelopmentService(firmware_mode=Mock(return_value={'fsm_id': 0, 'stale': False, 'control_busy': False}))
        ready = threading.Event()
        ready.set()
        service.switcher = SimpleNamespace(
            mode=Mock(return_value=mode), process=SimpleNamespace(poll=lambda: None, stdin=io.StringIO()),
            ready=ready, lock=threading.Lock(), fsm_state=state,
            last_state=time.monotonic(), last_cmd=time.monotonic(), return_pending=False,
        )
        return service

    def test_motion_requires_confirmed_ownership_and_velocity(self):
        service = self.service()
        self.assertIn('sit_down', service.status()['available_actions'])
        service.switcher.fsm_state = 'Passive'
        self.assertNotIn('sit_down', service.status()['available_actions'])
        with self.assertRaises(RuntimeError):
            service.execute('sit_down')
        self.assertEqual(service.switcher.process.stdin.getvalue(), '')

    def test_stand_up_only_from_the_held_seat(self):
        for state in ['Passive', 'FixStand', 'Velocity', 'Mimic_SitDown', 'Mimic_StandUp']:
            self.assertNotIn('stand_up', self.service(state).status()['available_actions'])
        service = self.service('SeatHold')
        self.assertEqual(service.status()['available_actions'], ['stand_up'])
        self.assertEqual(service.status()['available_switches'], [])

        def controller(command):
            self.assertEqual(command, 'WEB_STAND_UP\n')
            service.switcher.fsm_state = 'Mimic_StandUp'
        service.switcher.process.stdin = SimpleNamespace(write=controller, flush=lambda: None)
        self.assertEqual(service.execute('stand_up')['state'], 'Mimic_StandUp')

    def test_web_actions_match_the_controller_config(self):
        import re

        import yaml

        from backend.features.development.service import ACTIONS, CONTROLLER
        fsm = yaml.safe_load((CONTROLLER / 'config/config.yaml').read_text())['FSM']
        commands = dict(re.findall(r'"(WEB_\w+)"\) fsm->requestWebState\((\d+)\)', (CONTROLLER / 'main.cpp').read_text()))
        for command, sources, target in ACTIONS.values():
            self.assertEqual(int(commands[command]), fsm['_'][target]['id'])
            for source in sources:
                ends = [*fsm[source]['transitions'], fsm[source].get('end_state')]
                self.assertIn(target, ends, source)

    def test_stale_telemetry_or_firmware_conflict_disables_actions(self):
        service = self.service()
        service.switcher.last_state = 0
        self.assertEqual(service.status()['available_actions'], [])
        service.switcher.last_state = time.monotonic()
        service.switcher.mode.return_value = 'ai'
        self.assertEqual(service.status()['available_actions'], [])

    def test_handover_pending_disables_actions(self):
        service = self.service()
        service.switcher.return_pending = True
        self.assertEqual(service.status()['available_actions'], [])

    def test_busy_status_disables_actions(self):
        service = self.service()
        with service.lock:
            self.assertTrue(service.status()['busy'])
            with self.assertRaises(RuntimeError):
                service.execute('sit_down')

    def test_switches_follow_confirmed_owner(self):
        service = self.service('Passive')
        self.assertEqual(service.status()['available_switches'], ['firmware'])
        service.switcher.process = None
        service.switcher.mode.return_value = 'ai'
        from unittest.mock import patch
        with patch.object(type(service.binary), 'is_file', return_value=True):
            self.assertEqual(service.status()['available_switches'], ['r1_control'])
        with self.assertRaises(RuntimeError):
            service.execute('firmware')
        service.switcher.mode.return_value = ''
        self.assertEqual(service.status()['available_switches'], [])

    def test_return_requires_passive_even_for_pending_handover(self):
        for state in ['FixStand', 'Velocity', 'Mimic_OneLeg']:
            service = self.service(state)
            service.switcher.firmware = Mock()
            self.assertEqual(service.status()['available_switches'], [])
            with self.assertRaises(RuntimeError):
                service.execute('firmware')
            service.switcher.firmware.assert_not_called()
        service = self.service('Passive')
        service.switcher.return_pending = True
        self.assertEqual(service.status()['available_switches'], [])

    def test_takeover_requires_live_zero_torque(self):
        from unittest.mock import patch
        service = self.service()
        service.switcher.process = None
        service.switcher.mode.return_value = 'ai'
        for mode in [dict(fsm_id=1, stale=False, control_busy=False),
                     dict(fsm_id=4, stale=False, control_busy=False),
                     dict(fsm_id=0, stale=True, control_busy=False),
                     dict(fsm_id=0, stale=False, control_busy=True)]:
            service.firmware_mode.return_value = mode
            with patch.object(type(service.binary), 'is_file', return_value=True):
                self.assertEqual(service.status()['available_switches'], [])
                with self.assertRaises(RuntimeError):
                    service.execute('r1_control')
        service.firmware_mode.side_effect = RuntimeError('Query failed')
        self.assertEqual(service.status()['available_switches'], [])

    def test_firmware_label_survives_missing_confirmation_without_unlocking(self):
        from unittest.mock import patch
        service = self.service()
        service.switcher.process = None
        service.switcher.mode.return_value = 'ai'
        with patch.object(type(service.binary), 'is_file', return_value=True):
            first = service.status()
            self.assertEqual(first['state'], 'ZERO TORQUE')
            self.assertFalse(first['state_stale'])
            service.firmware_mode.return_value = dict(fsm_id=0, stale=True, control_busy=False)
            stale = service.status()
            self.assertEqual(stale['state'], 'ZERO TORQUE')
            self.assertTrue(stale['state_stale'])
            self.assertEqual(stale['available_switches'], [])
            service.firmware_mode.side_effect = RuntimeError('timeout')
            failed = service.status()
            self.assertEqual(failed['state'], 'ZERO TORQUE')
            self.assertEqual(failed['state_error'], 'timeout')
            with service.lock:
                busy = service.status()
                self.assertEqual(busy['state'], 'ZERO TORQUE')
                self.assertEqual(busy['available_switches'], [])

    def test_passive_and_crouch_follow_fsm(self):
        service = self.service()
        self.assertNotIn('passive', service.status()['available_actions'])
        self.assertIn('crouch_walk', service.status()['available_actions'])
        service.switcher.fsm_state = 'Passive'
        self.assertNotIn('passive', service.status()['available_actions'])
        self.assertNotIn('crouch_walk', service.status()['available_actions'])
        service.switcher.fsm_state = 'Mimic_CrouchWalk'
        self.assertNotIn('passive', service.status()['available_actions'])
        self.assertIn('velocity', service.status()['available_actions'])

    def test_exercise_cannot_be_stopped_into_locomotion(self):
        service = self.service('Mimic_Exercise')
        self.assertEqual(service.status()['available_actions'], [])
        with self.assertRaises(RuntimeError):
            service.execute('velocity')
        self.assertEqual(service.switcher.process.stdin.getvalue(), '')

    def test_passive_from_stand_only(self):
        service = self.service('FixStand')
        self.assertIn('passive', service.status()['available_actions'])
        service.switcher.fsm_state = 'Velocity'
        with self.assertRaises(RuntimeError):
            service.execute('passive')
        self.assertEqual(service.switcher.process.stdin.getvalue(), '')

    def test_new_commands_wait_for_state_confirmation(self):
        for action, command, target in [('passive', 'WEB_PASSIVE', 'Passive'),
                                        ('crouch_walk', 'WEB_CROUCH_WALK', 'Mimic_CrouchWalk'),
                                        ('exercise', 'WEB_EXERCISE', 'Mimic_Exercise')]:
            service = self.service('FixStand' if action == 'passive' else 'Velocity')
            before = service._status()
            after = dict(before, state=target)
            service._status = Mock(side_effect=[before, after])
            result = service.execute(action)
            self.assertEqual(result['state'], target)
            self.assertEqual(service.switcher.process.stdin.getvalue(), command + '\n')

    def test_repeated_takeover_does_not_launch_second_controller(self):
        service = self.service()
        with self.assertRaises(RuntimeError):
            service.execute('r1_control')


if __name__ == '__main__':
    unittest.main()

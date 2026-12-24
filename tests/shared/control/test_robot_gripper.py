import unittest
from unittest.mock import Mock, patch

from backend.shared.control import gripper


class GripperOpeningTests(unittest.TestCase):
    def test_calibrated_percentage_mapping(self):
        self.assertEqual(gripper.opening_position(0), 690)
        self.assertEqual(gripper.opening_position(50), 1165)
        self.assertEqual(gripper.opening_position(25), 928)
        for value in (-1, 50.1, 100, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                gripper.opening_position(value)

    def test_left_gripper_uses_its_own_calibration_and_full_range(self):
        self.assertEqual(gripper.opening_position(0, 'left'), 889)
        self.assertEqual(gripper.opening_position(100, 'left'), 1514)
        self.assertEqual(gripper.target_position('open', side='left'), 1514)
        self.assertEqual(gripper.target_position('open', side='right'), 1165)
        self.assertIsNone(gripper.target_position('status', side='left'))
        with self.assertRaises(ValueError):
            gripper.opening_position(100.5, 'left')
        with self.assertRaises(ValueError):
            gripper.target_position('open', side='middle')

    def test_left_commands_address_servo_4(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 1400}
        ), patch.object(gripper, 'goto') as move:
            gripper.command('close', side='left')
            move.assert_called_once_with(factory.return_value, 4, 889, guard=True)
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 900}
        ), patch.object(gripper, 'goto') as move:
            gripper.command('open', side='left')
            move.assert_called_once_with(factory.return_value, 4, 1514, guard=False)

    def test_opening_percent_uses_the_servo_calibration(self):
        bus = Mock()
        bus.read.side_effect = [bytes([0x84, 0x04]) + bytes(13), b"\x01"]   # position 1156
        self.assertEqual(gripper.status(bus, 4)['opening_percent'], 42.7)

    def test_partial_closing_is_guarded_and_bus_is_closed(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 1500}
        ), patch.object(gripper, 'goto', return_value={'position': 1165}) as move:
            gripper.command('set', 50)
            move.assert_called_once_with(factory.return_value, 6, 1165, guard=True)
            factory.return_value.ser.close.assert_called_once()

    def test_opening_can_release_load(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 690}
        ), patch.object(gripper, 'goto') as move:
            gripper.command('set', 50)
            move.assert_called_once_with(factory.return_value, 6, 1165, guard=False)

    def test_failure_closes_port_and_does_not_retry(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 1500}
        ), patch.object(gripper, 'goto', side_effect=IOError('unknown')) as move:
            with self.assertRaises(IOError):
                gripper.command('set', 25)
            move.assert_called_once()
            factory.return_value.ser.close.assert_called_once()
        self.assertFalse(gripper._LOCK.locked())

    def test_overload_holds_measured_position(self):
        bus = Mock()
        state = {'position': 1200, 'load_%': 65}
        with patch.object(gripper, 'status', return_value=state), patch.object(
            gripper.time, 'sleep'
        ):
            self.assertEqual(gripper.goto(bus, 6, 900, guard=True), state)
        self.assertEqual(bus.write.call_args.args, (6, gripper.R_GOAL, [176, 4]))


class GripperResponseTests(unittest.TestCase):
    def test_servo_error_is_distinct_from_bad_payload(self):
        bus = gripper.STS.__new__(gripper.STS)
        bus._tx = Mock()
        bus._rx = Mock(return_value=(0x08, bytes(15)))
        with self.assertRaisesRegex(IOError, "error byte 0x08"):
            bus.read(6, 56, 15)
        bus._tx.assert_called_once()

    def test_short_payload_reports_lengths(self):
        bus = gripper.STS.__new__(gripper.STS)
        bus._tx = Mock()
        bus._rx = Mock(return_value=(0, bytes(2)))
        with self.assertRaisesRegex(IOError, "expected 15 bytes, received 2"):
            bus.read(6, 56, 15)

    def test_write_fault_preserves_code_and_does_not_retry(self):
        bus = gripper.STS.__new__(gripper.STS)
        bus._tx = Mock()
        bus._rx = Mock(return_value=(0x08, b""))
        with self.assertRaisesRegex(IOError, "0x08"):
            bus.write(6, 42, [0, 4])
        bus._tx.assert_called_once()

    def test_status_fault_blocks_motion_before_torque_enable(self):
        with patch.object(gripper, 'STS'), patch.object(
            gripper, 'status', return_value={'position': 1200, 'error': 8}
        ), patch.object(gripper, 'goto') as move:
            with self.assertRaisesRegex(IOError, "motion blocked"):
                gripper.command('close')
            move.assert_not_called()

    def test_overload_response_keeps_payload_for_load_guard(self):
        bus = gripper.STS.__new__(gripper.STS)
        bus._tx = Mock()
        bus._rx = Mock(return_value=(0x20, bytes(15)))
        self.assertEqual(bus.read(6, 56, 15), bytes(15))
        self.assertEqual(bus.response_error, 0x20)

    def test_overload_ack_does_not_abort_hold(self):
        bus = gripper.STS.__new__(gripper.STS)
        bus._tx = Mock()
        bus._rx = Mock(return_value=(0x20, b""))
        bus.write(6, 42, [0, 4])
        bus._tx.assert_called_once()

    def test_overload_warning_reaches_hold_even_with_low_reported_load(self):
        bus = Mock()
        state = {'position': 1200, 'load_%': 4, 'error': 32}
        with patch.object(gripper, 'status', return_value=state), patch.object(gripper.time, 'sleep'):
            gripper.goto(bus, 6, 900, guard=True)
        self.assertEqual(bus.write.call_args.args, (6, gripper.R_GOAL, [176, 4]))

    def test_open_is_allowed_after_overload(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 1000, 'error': 32}
        ), patch.object(gripper, 'goto') as move:
            gripper.command('open')
            move.assert_called_once_with(factory.return_value, 6, 1165, guard=False)

    def test_closing_at_existing_overload_only_holds(self):
        with patch.object(gripper, 'STS') as factory, patch.object(
            gripper, 'status', return_value={'position': 1200, 'error': 32}
        ), patch.object(gripper, 'goto') as move:
            gripper.command('close')
            move.assert_not_called()
            factory.return_value.write.assert_called_once_with(6, gripper.R_GOAL, [176, 4])


class GripperPortTests(unittest.TestCase):
    def test_default_port_prefers_env_then_existing_adapter(self):
        import os
        from unittest.mock import patch

        from backend.shared.control import gripper as robot_gripper
        with patch.dict(os.environ, {"GRIPPER_PORT": "/dev/custom"}):
            self.assertEqual(robot_gripper.default_port(), "/dev/custom")
        env = {k: v for k, v in os.environ.items() if k != "GRIPPER_PORT"}
        with patch.dict(os.environ, env, clear=True):
            with patch("os.path.exists", lambda p: p == "/dev/ttyCH343USB0"):   # Jetson
                self.assertEqual(robot_gripper.default_port(), "/dev/ttyCH343USB0")
            with patch("os.path.exists", lambda p: p == "/dev/ttyACM0"):        # PC
                self.assertEqual(robot_gripper.default_port(), "/dev/ttyACM0")

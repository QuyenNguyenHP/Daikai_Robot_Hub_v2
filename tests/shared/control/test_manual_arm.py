import math
import unittest
from unittest.mock import Mock, patch

from backend.shared.control.manual_arm import (
    HOME,
    JOINT_LIMITS,
    run_manual,
    validate_pose,
)
from backend.shared.control.service import (
    RobotControlBusyError,
    RobotControlService,
    RobotControlStateError,
)


class ManualArmTests(unittest.TestCase):
    def test_home_matches_recording_and_mirrors(self):
        self.assertEqual(HOME[22], -0.092380)
        self.assertEqual(HOME[15], HOME[22])
        for left, right in ((16, 23), (17, 24), (19, 26)):
            self.assertEqual(HOME[left], -HOME[right])

    def test_rejects_invalid_targets(self):
        values = {str(i): q for i, q in HOME.items()}
        self.assertEqual(validate_pose(values), HOME)
        for bad in (float('nan'), float('inf'), JOINT_LIMITS[22][1] + 0.001):
            with self.assertRaises(ValueError):
                validate_pose(dict(values, **{'22': bad}))
        with self.assertRaises(ValueError):
            validate_pose({})

    def test_live_fsm_failure_never_starts_worker(self):
        service = RobotControlService('test')
        service._client_instance = Mock()
        service._fsm_id = Mock(return_value=4)
        with self.assertRaises(RobotControlStateError):
            service.manual_arm('apply', {str(i): q for i, q in HOME.items()})
        self.assertFalse(service._manual_active)
        self.assertIsNone(service._polishing_thread)

    def test_arm_session_blocks_velocity(self):
        service = RobotControlService('test')
        service._polishing_thread = Mock()
        service._polishing_thread.is_alive.return_value = True
        with self.assertRaises(RobotControlBusyError):
            service.execute_velocity(0, 0, 0, 0.1)

    def test_expired_session_releases_without_target(self):
        service = RobotControlService('test')
        service._manual_target = HOME
        with patch('backend.shared.control.manual_arm.PolishingController') as factory:
            run_manual(service)
            factory.return_value.move_to.assert_not_called()
            factory.return_value.close.assert_called_once()

    def test_initialization_failure_closes_reader_and_publisher(self):
        service = RobotControlService('test')
        with patch('backend.shared.control.manual_arm.PolishingController') as factory:
            factory.return_value.initialize.side_effect = RuntimeError('no telemetry')
            with self.assertRaises(RuntimeError):
                run_manual(service)
            factory.return_value.subscriber.Close.assert_called_once()
            factory.return_value.publisher.Close.assert_called_once()
            factory.return_value.close.assert_not_called()

class LiveTargetTests(unittest.TestCase):
    def test_reverses_toward_latest_target_without_finishing_old_target(self):
        from backend.shared.control.manual_arm import follow_target
        first = follow_target({22: 0.0, 13: 1.0}, {22: 0.4}, 0.01)
        second = follow_target(first, {22: -0.4}, 0.01)
        self.assertGreater(first[22], 0)
        self.assertLess(second[22], first[22])
        self.assertEqual(second[13], 1.0)

    def test_repeated_updates_remain_speed_bounded_and_do_not_overshoot(self):
        from backend.shared.control.manual_arm import follow_target
        current = {22: 0.0}
        for tick in range(1000):
            goal = 0.3 if tick % 200 < 100 else -0.3
            updated = follow_target(current, {22: goal}, 0.01)
            self.assertLessEqual(abs(updated[22] - current[22]), math.radians(40) * .01 + 1e-12)
            self.assertLessEqual(abs(goal - updated[22]), abs(goal - current[22]) + 1e-12)
            current = updated
        self.assertEqual(follow_target({22: 0}, {22: 0.0001}, .01)[22], 0.0001)

class PartialJointTests(unittest.TestCase):
    def test_single_slider_target_is_valid(self):
        self.assertEqual(validate_pose({'22': HOME[22] + 0.1}), {22: HOME[22] + 0.1})
        with self.assertRaises(ValueError):
            validate_pose({'13': 0.0})

    def test_other_arm_and_other_joints_keep_startup_positions(self):
        from backend.shared.control.manual_arm import follow_target
        measured = {i: q + 0.2 for i, q in HOME.items()}
        measured[13] = 0.7
        commanded = dict(measured)
        for _ in range(1000):
            commanded = follow_target(commanded, {22: HOME[22] - .1}, .01)
        self.assertAlmostEqual(commanded[22], HOME[22] - .1)
        for index in measured:
            if index != 22:
                self.assertEqual(commanded[index], measured[index])

    def test_existing_session_merges_targets(self):
        service = RobotControlService('test')
        service._manual_active = True
        service._manual_deadline = float("inf")
        service._manual_target = {22: HOME[22] + .1}
        service._client_instance = Mock()
        service._fsm_id = Mock(return_value=811)
        service.manual_arm('apply', {'18': HOME[18] + .1})
        self.assertEqual(service._manual_target, {22: HOME[22] + .1, 18: HOME[18] + .1})

    def test_new_session_does_not_reuse_previous_session_targets(self):
        service = RobotControlService('test')
        service._manual_target = dict(HOME)
        service._client_instance = Mock()
        service._fsm_id = Mock(return_value=811)
        with patch('backend.shared.control.service.threading.Thread'):
            service.manual_arm('apply', {'22': HOME[22] + .1})
        self.assertEqual(service._manual_target, {22: HOME[22] + .1})


class ManualArmLeaseTests(unittest.TestCase):
    def test_both_locomotion_modes_allow_start(self):
        for mode in (811, 816):
            with self.subTest(mode=mode):
                service = RobotControlService('test')
                service._client_instance = Mock()
                service._fsm_id = Mock(return_value=mode)
                with patch('backend.shared.control.service.threading.Thread'):
                    status = service.manual_arm('apply', {'22': HOME[22]})
                self.assertTrue(status['manual_arm_active'])
                self.assertEqual(status['last_fsm_id'], mode)

    def test_repeated_heartbeats_hold_without_movement_lock(self):
        service = RobotControlService('test')
        service._manual_active = True
        service._manual_deadline = 6.0
        service._manual_target = {22: HOME[22]}
        service._mode_fsm_id = Mock(return_value=816)
        with service._lock:
            for now in range(1, 25):
                with patch('backend.shared.control.service.time.monotonic', return_value=now):
                    status = service.manual_arm('heartbeat')
                self.assertEqual(service._manual_deadline, now + 6.0)
                self.assertEqual(status['manual_arm_targets_rad'], {22: HOME[22]})
        self.assertEqual(service._mode_fsm_id.call_count, 24)

    def test_incompatible_mode_stops_hold_without_renewing(self):
        service = RobotControlService('test')
        service._manual_active = True
        service._manual_deadline = 6.0
        service._mode_fsm_id = Mock(return_value=4)
        service.manual_arm('heartbeat')
        self.assertTrue(service._polishing_stop.is_set())
        self.assertEqual(service._manual_deadline, 6.0)


class ManualArmSettingsTests(unittest.TestCase):
    def test_home_and_both_endpoints_are_valid_for_each_joint(self):
        from backend.shared.control.manual_arm import MODEL_LIMITS
        for index, (lower, upper) in JOINT_LIMITS.items():
            with self.subTest(index=index):
                self.assertAlmostEqual(lower - MODEL_LIMITS[index][0], math.radians(1))
                self.assertAlmostEqual(MODEL_LIMITS[index][1] - upper, math.radians(1))
                for target in (lower, HOME[index], upper):
                    self.assertEqual(validate_pose({str(index): target}), {index: target})
                for target in (lower - .001, upper + .001):
                    with self.assertRaises(ValueError):
                        validate_pose({str(index): target})
        for index, sign in ((16, -1), (23, 1)):
            with self.assertRaises(ValueError):
                validate_pose({str(index): HOME[index] + sign * math.radians(30)})

    def test_speed_update_preserves_targets_and_requires_an_active_session(self):
        from backend.shared.control.manual_arm import follow_target
        service = RobotControlService('test')
        service._client_instance = Mock()
        service._fsm_id = Mock(return_value=816)
        service.manual_arm('speed', speed_deg_s=30)
        service._client_instance.assert_not_called()
        service._manual_active = True
        service._manual_deadline = float('inf')
        service._manual_target = {22: .2}
        service.manual_arm('speed', speed_deg_s=30)
        self.assertEqual(service._manual_target, {22: .2})
        self.assertAlmostEqual(follow_target({22: 0}, {22: .2}, .01, service._manual_speed_deg_s)[22],
                               math.radians(30) * .01)
        service.manual_arm('speed', speed_deg_s=60)
        self.assertAlmostEqual(follow_target({22: 0}, {22: .2}, .01, service._manual_speed_deg_s)[22],
                               math.radians(60) * .01)
        for speed in (29, 61):
            with self.assertRaises(RobotControlStateError):
                service.manual_arm('speed', speed_deg_s=speed)
        self.assertEqual(service._manual_speed_deg_s, 60)

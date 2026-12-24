import threading
import unittest
from unittest.mock import Mock, call, patch

from backend.features.robot_navigation.auto_walk import RobotAutoWalkService
from backend.shared.control.service import RobotControlService
from backend.shared.vision.stereo_detection import RobotStereoDetectionService


class StopResponsivenessTests(unittest.TestCase):
    def test_smooth_velocity_ramps_and_stops_within_duration(self):
        controller = RobotControlService(network_interface="test")
        client = Mock()
        client.SetVelocity.return_value = 0
        clock = [0.0]

        def advance(delay):
            clock[0] += delay

        with patch.object(controller, "_client_instance", return_value=client), \
             patch.object(controller, "_require_arm_ready"), \
             patch.object(controller, "_require_locomotion"), \
             patch("backend.shared.control.service.time.monotonic", side_effect=lambda: clock[0]), \
             patch("backend.shared.control.service.time.sleep", side_effect=advance):
            controller.execute_velocity(0.4, 0, -0.8, 1.0, smooth=True)
        velocities = [args.args for args in client.SetVelocity.call_args_list]
        self.assertLess(velocities[0][0], 0.1)
        self.assertAlmostEqual(max(v[0] for v in velocities), 0.4)
        self.assertLess(velocities[-2][0], 0.1)
        self.assertEqual(velocities[-1][:3], (0, 0, 0))
        self.assertAlmostEqual(clock[0], 1.0)
        for vx, vy, omega, duration in velocities[:-1]:
            self.assertEqual(vy, 0)
            self.assertAlmostEqual(omega, -2 * vx)
            self.assertGreater(duration, 0)
            self.assertLessEqual(duration, 1.0)

    def test_stop_interrupts_smooth_ramp_immediately(self):
        controller = RobotControlService(network_interface="test")
        event = threading.Event()
        client = Mock()

        def velocity(*args):
            event.set()
            return 0

        client.SetVelocity.side_effect = velocity
        with patch.object(controller, "_client_instance", return_value=client), \
             patch.object(controller, "_require_arm_ready"), \
             patch.object(controller, "_require_locomotion"):
            controller.execute_velocity(0.4, 0, 0, 1.0, stop_event=event, smooth=True)
        self.assertEqual(client.SetVelocity.call_count, 2)
        self.assertEqual(client.SetVelocity.call_args.args[:3], (0, 0, 0))

    def test_releasing_walk_does_not_join_or_stop_visible_camera(self):
        detector = RobotStereoDetectionService()
        detector._active_views.add("depth")
        detector._depth_consumers.add("autonomous_walk")
        detector._thread = Mock()
        detector.release_depth_consumer("autonomous_walk")
        detector._thread.join.assert_not_called()
        self.assertFalse(detector._stop_event.is_set())
        self.assertEqual(detector._active_views, {"depth"})

    def test_releasing_last_consumer_signals_camera_without_join(self):
        detector = RobotStereoDetectionService()
        detector._depth_consumers.add("autonomous_walk")
        detector._thread = Mock()
        detector.release_depth_consumer("autonomous_walk")
        detector._thread.join.assert_not_called()
        self.assertTrue(detector._stop_event.is_set())

    def test_stop_acknowledges_request_without_waiting_for_worker(self):
        walk = RobotAutoWalkService(Mock(), Mock(network_interface="test"))
        walk._thread = Mock()
        walk._thread.is_alive.return_value = True
        status = walk.stop()
        walk._thread.join.assert_not_called()
        self.assertTrue(status["running"])
        self.assertTrue(status["stop_requested"])

    def test_stop_interrupts_movement_wait_and_sends_zero_velocity(self):
        controller = RobotControlService(network_interface="test")
        event = threading.Event()
        client = Mock()

        def velocity(*args):
            event.set()
            return 0

        client.SetVelocity.side_effect = velocity
        with patch.object(controller, "_client_instance", return_value=client), \
             patch.object(controller, "_require_arm_ready"), \
             patch.object(controller, "_require_locomotion"), \
             patch("backend.shared.control.service.time.sleep", side_effect=AssertionError("Must use interruptible wait")):
            controller.execute_velocity(0.1, 0, 0, 1.0, stop_event=event)
        self.assertEqual(client.SetVelocity.call_args_list, [
            call(0.1, 0, 0, 1.0), call(0.0, 0.0, 0.0, 1.0),
        ])

    def test_stop_requested_before_motion_prevents_velocity_command(self):
        controller = RobotControlService(network_interface="test")
        event = threading.Event()
        event.set()
        client = Mock()
        with patch.object(controller, "_client_instance", return_value=client), \
             patch.object(controller, "_require_arm_ready"), \
             patch.object(controller, "_require_locomotion"):
            result = controller.execute_velocity(0.1, 0, 0, 1.0, stop_event=event)
        client.SetVelocity.assert_not_called()
        self.assertTrue(result["cancelled"])

    def test_restart_while_camera_is_stopping_reports_busy_without_reopening_views(self):
        from backend.shared.vision.stereo_detection import RobotStereoStateError
        detector = RobotStereoDetectionService()
        detector._thread = Mock()
        detector._thread.is_alive.return_value = True
        detector._stop_event.set()
        with self.assertRaisesRegex(RobotStereoStateError, "still stopping"):
            detector.start("depth")
        self.assertEqual(detector._active_views, set())

"""Offline handover checks. No SDK imports or robot commands."""
import contextlib
import io
import unittest
import time
from pathlib import Path
from unittest.mock import Mock, patch

from switch_controller import Switcher


class HandoverTests(unittest.TestCase):
    def setUp(self):
        self.msc = Mock()
        self.switcher = Switcher(self.msc, Path("/unused/r1_ctrl"), 0.2)
        self.switcher.quiet_channel = Mock()

    def test_select_timeout_is_verified_without_resending(self):
        self.msc.CheckMode.side_effect = [(0, {"name": ""}), (0, {"name": "ai"})]
        self.msc.SelectMode.return_value = (3104, None)
        with contextlib.redirect_stdout(io.StringIO()):
            self.switcher.firmware()
        self.msc.SelectMode.assert_called_once_with("ai")

    def test_failed_stop_blocks_select(self):
        self.switcher.stop_owned = Mock(side_effect=RuntimeError("still running"))
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            self.switcher.firmware()
        self.msc.SelectMode.assert_not_called()

    def test_live_lowcmd_blocks_select(self):
        self.msc.CheckMode.return_value = (0, {"name": ""})
        self.switcher.quiet_channel.side_effect = RuntimeError("active publisher")
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            self.switcher.firmware()
        self.msc.SelectMode.assert_not_called()

    def test_unexpected_mode_blocks_release_and_launch(self):
        self.msc.CheckMode.return_value = (0, {"name": "other"})
        with patch("switch_controller.subprocess.Popen") as launch:
            with self.assertRaises(RuntimeError):
                self.switcher.takeover("unused")
            launch.assert_not_called()
        self.msc.ReleaseMode.assert_not_called()

    def test_release_timeout_does_not_launch_without_confirmation(self):
        self.msc.CheckMode.return_value = (0, {"name": "ai"})
        self.msc.ReleaseMode.return_value = (3104, None)
        with patch("switch_controller.subprocess.Popen") as launch:
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
                self.switcher.takeover("unused")
            launch.assert_not_called()

    def test_status_distinguishes_released_from_owned_passive(self):
        self.msc.CheckMode.return_value = (0, {"name": ""})
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.switcher.status()
        self.assertIn("RELEASED / no owned", out.getvalue())
        self.switcher.process = Mock()
        self.switcher.process.poll.return_value = None
        self.switcher.ready.set()
        self.switcher.fsm_state = "Passive"
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.switcher.status()
        self.assertIn("R1_CTRL / Passive", out.getvalue())

    def test_policy_state_is_reported_instead_of_passive(self):
        self.msc.CheckMode.return_value = (0, {"name": ""})
        self.switcher.process = Mock()
        self.switcher.process.poll.return_value = None
        self.switcher.ready.set()
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.switcher.handle_output("R1_FSM_STATE:Mimic_OneLeg")
            self.switcher.status()
        self.assertIn("R1_CTRL / Mimic_OneLeg", out.getvalue())

    def test_passive_ack_required_before_termination(self):
        process = Mock()
        process.poll.return_value = None
        self.switcher.process = process
        self.switcher.last_state = time.monotonic()
        order = []

        def ack():
            order.append("passive-published")
            self.switcher.handle_output("R1_HANDOVER_PASSIVE_READY")

        process.stdin.flush.side_effect = ack
        process.send_signal.side_effect = lambda _: order.append("terminate")
        self.switcher.stop_owned()
        self.assertEqual(order, ["passive-published", "terminate"])
        process.stdin.write.assert_called_once_with("HANDOVER_PASSIVE\n")
        self.assertIsNone(self.switcher.process)

    def test_missing_ack_never_kills_running_policy(self):
        process = Mock()
        process.poll.return_value = None
        self.switcher.process = process
        with self.assertRaisesRegex(RuntimeError, "not acknowledged"):
            self.switcher.stop_owned()
        process.send_signal.assert_not_called()
        self.assertIs(self.switcher.process, process)

    def test_stale_telemetry_blocks_stop_even_with_ack(self):
        process = Mock()
        process.poll.return_value = None
        self.switcher.process = process
        process.stdin.flush.side_effect = lambda: self.switcher.passive_ack.set()
        with self.assertRaisesRegex(RuntimeError, "fresh lowstate"):
            self.switcher.stop_owned()
        process.send_signal.assert_not_called()

    def test_return_retry_does_not_reselect_already_active_ai(self):
        self.switcher.return_pending = True
        self.msc.CheckMode.return_value = (0, {"name": "ai"})
        with contextlib.redirect_stdout(io.StringIO()):
            self.switcher.firmware()
        self.msc.SelectMode.assert_not_called()
        self.switcher.quiet_channel.assert_not_called()
        self.assertFalse(self.switcher.return_pending)

    def test_takeover_launches_full_controller_with_handover_pipe(self):
        self.msc.CheckMode.return_value = (0, {"name": ""})
        process = Mock()
        process.poll.return_value = None

        def ready():
            self.switcher.last_state = self.switcher.last_cmd = time.monotonic()
            self.switcher.handle_output("R1_FSM_STATE:Passive")
            self.switcher.handle_output("R1_CONTROLLER_READY")

        with patch("switch_controller.subprocess.Popen", return_value=process) as launch:
            with patch("switch_controller.threading.Thread") as thread:
                thread.return_value.start.side_effect = ready
                with contextlib.redirect_stdout(io.StringIO()):
                    self.switcher.takeover("unused")
        command = launch.call_args.args[0]
        self.assertIn("--handover-stdin", command)
        self.assertNotIn("--passive-only", command)
        self.assertEqual(launch.call_args.kwargs["stdin"], -1)  # subprocess.PIPE


if __name__ == "__main__":
    unittest.main()

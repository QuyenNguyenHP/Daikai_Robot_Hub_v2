"""Hardware-free lifecycle tests for the Quest teleoperation launcher.

Gripper, camera server and teleop are replaced by small Python processes; no
DDS, robot, serial port or camera is touched.
"""

import os
import shutil
import sys
import tempfile
import textwrap
import time
import unittest
import uuid
from unittest.mock import patch

from backend.robot_teleoperation import (
    RobotTeleoperationService,
    TeleoperationConfig,
    TeleoperationError,
    TeleoperationStateError,
)


FAKE_TELEOP = textwrap.dedent(
    """
    import json, signal, sys, time, zmq
    data_addr, hb_addr = sys.argv[1], sys.argv[2]
    ctx = zmq.Context.instance()
    rep = ctx.socket(zmq.REP); rep.bind(data_addr)
    pub = ctx.socket(zmq.PUB); pub.bind(hb_addr)
    def done(*_):
        print("going home", flush=True); sys.exit(0)
    signal.signal(signal.SIGINT, done)
    print("teleop up", flush=True)
    while True:
        pub.send_json({"READY": True})
        if rep.poll(50):
            msg = rep.recv_json()
            rep.send_json({"repid": msg["reqid"], "status": "ok"})
            print("cmd", msg["cmd"], flush=True)
            if msg["cmd"] == "CMD_STOP":
                done()
    """
)


def wait_for(predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


class TeleoperationLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.teleop_script = os.path.join(self.tmp, "fake_teleop.py")
        with open(self.teleop_script, "w") as handle:
            handle.write(FAKE_TELEOP)
        tag = uuid.uuid4().hex
        self.service = RobotTeleoperationService(network_interface="test0")
        self.service.IPC_DATA = f"ipc://@robot_hub_test_data_{tag}.ipc"
        self.service.IPC_HEARTBEAT = f"ipc://@robot_hub_test_hb_{tag}.ipc"
        self.gripper_ok = True
        self.camera_ready = True
        py = sys.executable
        test = self

        def gripper_cmd(_config):
            return [py, "-c", f"import sys; print('pos 690'); sys.exit({0 if test.gripper_ok else 1})"]

        def camera_cmd(_config):
            text = "Running..." if test.camera_ready else "no camera"
            return [py, "-c", f"import time; print({text!r}, flush=True); time.sleep(60)"]

        def teleop_cmd(_config, xr_ip):
            test.launch_args = xr_ip
            return [py, test.teleop_script, test.service.IPC_DATA, test.service.IPC_HEARTBEAT]

        self.patches = [
            patch.object(TeleoperationConfig, "validate", lambda _self: None),
            patch.object(TeleoperationConfig, "gripper_status_command", gripper_cmd),
            patch.object(TeleoperationConfig, "camera_command", camera_cmd),
            patch.object(TeleoperationConfig, "teleop_command", teleop_cmd),
            patch.object(TeleoperationConfig, "teleop_dir", self.tmp),
            patch.object(TeleoperationConfig, "teleimager_dir", self.tmp),
            patch("backend.robot_teleoperation.interface_ipv4", return_value="10.0.0.5"),
        ]
        for item in self.patches:
            item.start()

    def tearDown(self):
        self.service.shutdown()
        wait_for(lambda: not self.service.status()["running"], 20)
        for item in self.patches:
            item.stop()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_full_session_start_track_stop(self):
        status = self.service.start("controller")
        self.assertTrue(status["running"])
        self.assertEqual(status["quest_url"], "https://10.0.0.5:8012/?ws=wss://10.0.0.5:8012")
        self.assertEqual(status["config"]["network_interface"], "test0")
        with self.assertRaises(TeleoperationStateError):
            self.service.start("controller")

        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        self.assertTrue(self.service.status()["camera_running"])
        self.assertEqual(self.launch_args, "10.0.0.5")

        self.assertTrue(self.service.begin_tracking()["tracking"])
        stopped = self.service.stop()
        self.assertTrue(stopped["stopping"])
        self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
        final = self.service.status()
        self.assertFalse(final["camera_running"])
        self.assertIsNone(final["error"])
        self.assertIn("[teleop] cmd CMD_STOP", final["output"])

    def test_gripper_failure_aborts_before_camera(self):
        self.gripper_ok = False
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: not self.service.status()["running"]))
        status = self.service.status()
        self.assertIn("Gripper servo not responding", status["error"])
        self.assertFalse(any(line.startswith("[camera]") for line in status["output"]))

    def test_camera_not_ready_times_out(self):
        self.camera_ready = False
        self.service.CAMERA_TIMEOUT_S = 1.0
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: not self.service.status()["running"]))
        self.assertIn("Camera server", self.service.status()["error"])
        self.assertFalse(self.service.status()["camera_running"])

    def test_stop_while_starting_never_launches_teleop(self):
        self.camera_ready = False
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "starting_camera"))
        self.service.stop()
        self.assertTrue(wait_for(lambda: not self.service.status()["running"]))
        status = self.service.status()
        self.assertFalse(any(line.startswith("[teleop]") for line in status["output"]))
        self.assertFalse(status["camera_running"])

    def test_hand_input_is_rejected_in_locomotion_mode(self):
        with self.assertRaises(TeleoperationError):
            self.service.start("hand")
        self.assertFalse(self.service.status()["running"])

    def test_tracking_refused_before_ready(self):
        with self.assertRaises(TeleoperationStateError):
            self.service.begin_tracking()
        with self.assertRaises(TeleoperationStateError):
            self.service.stop()


class TeleoperationConfigTests(unittest.TestCase):
    def test_teleop_command_matches_quest_launcher_in_motion_mode(self):
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "enp4s0"}):
            config = TeleoperationConfig()
        command = config.teleop_command("192.168.0.53")[-1]
        for expected in (
            "reference_script/teleop_hand_and_arm.py", "--gripper-side=right",
            "--head-pose 0.0135 0.1204", "--network-interface=enp4s0",
            "--img-server-ip=192.168.0.53",
        ):
            self.assertIn(expected, command)

    def test_all_launch_paths_are_inside_the_project(self):
        project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "enp4s0"}):
            config = TeleoperationConfig()
        for path in (config.xr_root, config.teleop_dir, config.teleimager_dir,
                     config.teleimager_src, config.gripper_script, config.script):
            self.assertTrue(os.path.realpath(path).startswith(project + os.sep), path)
            self.assertTrue(os.path.exists(path), path)
        self.assertNotIn("xr_teleoperate/", " ".join(config.camera_command()))

    def test_head_pose_is_bounded(self):
        with patch.dict(os.environ, {"XR_TELEOP_HEAD_POSE": "0.9 0", "XR_TELEOP_NETWORK_INTERFACE": "x"}), \
             patch("os.path.isfile", return_value=True), patch("os.path.isdir", return_value=True):
            with self.assertRaises(TeleoperationError):
                TeleoperationConfig().validate()

    def test_missing_robot_interface_is_rejected(self):
        env = {k: v for k, v in os.environ.items()
               if k not in ("UNITREE_NETWORK_INTERFACE", "XR_TELEOP_NETWORK_INTERFACE")}
        with patch.dict(os.environ, env, clear=True), \
             patch("os.path.isfile", return_value=True), patch("os.path.isdir", return_value=True):
            with self.assertRaisesRegex(TeleoperationError, "network interface"):
                TeleoperationConfig().validate()


if __name__ == "__main__":
    unittest.main()

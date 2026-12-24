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
from pathlib import Path
from unittest.mock import patch

from backend.core.errors import TeleoperationError, TeleoperationStateError
from backend.features.teleoperation.service import RobotTeleoperationService
from backend.features.teleoperation.xr_process import (
    TeleoperationConfig,
    TeleoperationRequestError,
    validate_xr_cameras,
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
            reply = {"repid": msg["reqid"], "status": "ok"}
            if msg["cmd"] == "CMD_GRIPPER":
                reply["data"] = {"side": msg["side"], "action": msg["action"], "position": msg.get("position")}
            rep.send_json(reply)
            print("cmd", msg["cmd"], flush=True)
            if msg["cmd"] == "CMD_STOP":
                done()
    """
)


class FakeRos2Camera:
    def __init__(self, running=False):
        self.running = running
        self.users = set()
        self.started_profiles = []
        self.stopped = False

    def status(self):
        return {"running": self.running, "connected": self.running, "users": sorted(self.users),
                "camera_profile": "rgb_depth_30", "error": None}

    def start(self, profile):
        self.started_profiles.append(profile)
        self.running = True

    def acquire(self, name):
        self.users.add(name)

    def release(self, name):
        self.users.discard(name)

    def frame_path(self):
        return "/dev/shm/r1-ros2-test/frame.npz"

    def stop(self):
        self.stopped = True
        self.running = False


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
        # teleimager_dir points here below; the session camera config is built from the real file.
        shutil.copy(TeleoperationConfig().camera_config_path, self.tmp)
        tag = uuid.uuid4().hex
        self.service = RobotTeleoperationService(network_interface="test0")
        self.service.IPC_DATA = f"ipc://@robot_hub_test_data_{tag}.ipc"
        self.service.IPC_HEARTBEAT = f"ipc://@robot_hub_test_hb_{tag}.ipc"
        self.gripper_ok = True
        self.second_gripper_ok = True
        self.second_gripper_failures = 0   # failed reads before the second gripper answers
        self.checked_ids = []
        self.camera_ready = True
        self.camera_script = None
        self.use_ros2 = False
        py = sys.executable
        test = self

        def gripper_cmd(config, servo_id=None):
            servo_id = servo_id or config.gripper_id
            test.checked_ids.append(servo_id)
            if servo_id == config.gripper_id:
                ok = test.gripper_ok
            elif test.second_gripper_failures > 0:
                test.second_gripper_failures -= 1
                ok = False
            else:
                ok = test.second_gripper_ok
            return [py, "-c", f"import sys; print('pos 690'); sys.exit({0 if ok else 1})"]

        def camera_cmd(_config):
            test.session_camera_config = _config.session_camera_config_path
            if test.camera_script:
                return [py, "-c", test.camera_script]
            text = "Running..." if test.camera_ready else "no camera"
            return [py, "-c", f"import time; print({text!r}, flush=True); time.sleep(60)"]

        def teleop_cmd(_config, xr_ip):
            test.launch_args = xr_ip
            return [py, test.teleop_script, test.service.IPC_DATA, test.service.IPC_HEARTBEAT]

        self.patches = [
            patch.object(TeleoperationConfig, "validate", lambda _self: None),
            patch.object(TeleoperationConfig, "uses_ros2_camera", lambda _self: test.use_ros2),
            patch.object(TeleoperationConfig, "gripper_status_command", gripper_cmd),
            patch.object(TeleoperationConfig, "camera_command", camera_cmd),
            patch.object(TeleoperationConfig, "teleop_command", teleop_cmd),
            patch.object(TeleoperationConfig, "teleop_dir", self.tmp),
            patch.object(TeleoperationConfig, "teleimager_dir", self.tmp),
            patch("backend.features.teleoperation.service.interface_ipv4", return_value="10.0.0.5"),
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

    def test_chosen_cameras_get_a_session_config_that_is_removed_afterwards(self):
        import yaml
        for selected, topics in (
            (["robot"], {"robot_camera"}),
            (["robot", "gripper"], {"robot_camera", "right_wrist_camera"}),
        ):
            with self.subTest(selected=selected):
                status = self.service.start("controller", selected)
                self.assertEqual(status["config"]["xr_cameras"], selected)
                self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
                path = self.session_camera_config
                self.assertTrue(path and os.path.isfile(path))
                with open(path) as handle:
                    cameras = yaml.safe_load(handle)
                enabled = {topic for topic, cfg in cameras.items() if isinstance(cfg, dict) and cfg.get("enable_zmq")}
                self.assertEqual(enabled, topics)
                self.service.stop()
                self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
                self.assertFalse(os.path.exists(path))

    def test_camera_free_session_skips_camera_startup_and_accepts_tracking(self):
        with patch.object(self.service, "_start_camera") as start_camera:
            self.service.start("controller", [])
            self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
            status = self.service.status()
            self.assertFalse(status["camera_running"])
            self.assertEqual(status["config"]["xr_cameras"], [])
            self.assertEqual(status["config"]["display_mode"], "pass-through")
            self.assertTrue(self.service.begin_tracking()["tracking"])
            self.service.stop()
            self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
            start_camera.assert_not_called()

    def test_invalid_camera_choice_is_rejected_before_launch(self):
        for cameras in (["d415", "gripper", "robot"], ["d415", "d415"], ["webcam"]):
            with self.assertRaises(TeleoperationRequestError):
                self.service.start("controller", cameras)
        self.assertFalse(self.service.status()["running"])

    def test_gripper_failure_aborts_before_camera(self):
        self.gripper_ok = False
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: not self.service.status()["running"]))
        status = self.service.status()
        self.assertIn("Gripper servo ID 6 not responding", status["error"])
        self.assertEqual(self.checked_ids, ["6", "6"])   # read once more before giving up
        self.assertFalse(any(line.startswith("[camera]") for line in status["output"]))

    def test_both_grippers_checked_and_web_commands_go_through_ipc(self):
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        self.assertEqual(self.checked_ids, ["6", "4"])
        status = self.service.status()
        self.assertEqual(status["config"]["grippers"], {"left": 4, "right": 6})
        self.assertIsNone(status["gripper_warning"])
        self.assertEqual(self.service.gripper("right", "set", 25),
                         {"side": "right", "action": "move", "position": 928})
        self.assertEqual(self.service.gripper("right", "open")["position"], 1165)   # 50% cap
        self.assertEqual(self.service.gripper("left", "open")["position"], 1514)    # full range
        self.assertEqual(self.service.gripper("left", "close")["position"], 889)
        self.assertEqual(self.service.gripper("left", "status"),
                         {"side": "left", "action": "status", "position": None})
        with self.assertRaises(ValueError):
            self.service.gripper("right", "set", 60)

    def test_missing_left_gripper_continues_with_right_only(self):
        self.second_gripper_ok = False
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        status = self.service.status()
        self.assertEqual(status["config"]["grippers"], {"left": None, "right": 6})
        self.assertIn("left gripper (ID 4) is not responding (exit code 1: pos 690)", status["gripper_warning"])
        self.assertEqual(self.checked_ids, ["6", "4", "4"])
        with self.assertRaisesRegex(TeleoperationStateError, "left gripper is not available"):
            self.service.gripper("left", "open")
        self.assertEqual(self.service.gripper("right", "close")["position"], 690)

    def test_left_gripper_that_answers_on_the_second_read_is_used(self):
        self.second_gripper_failures = 1
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        status = self.service.status()
        self.assertEqual(self.checked_ids, ["6", "4", "4"])
        self.assertEqual(status["config"]["grippers"], {"left": 4, "right": 6})
        self.assertIsNone(status["gripper_warning"])

    def test_gripper_commands_refused_while_not_ready(self):
        with self.assertRaises(TeleoperationStateError):
            self.service.gripper("right", "open")
        self.camera_ready = False
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "starting_camera"))
        with self.assertRaisesRegex(TeleoperationStateError, "Try again shortly"):
            self.service.gripper("right", "open")

    def test_missing_gripper_camera_is_reported_and_session_continues(self):
        self.camera_script = ("import time; print('CAMERA_UNAVAILABLE right_wrist_camera: not found', flush=True); "
                              "print('Running...', flush=True); time.sleep(60)")
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        status = self.service.status()
        self.assertTrue(status["camera_running"])
        self.assertEqual(status["camera_warning"], "Camera right_wrist_camera: not found.")

    def test_camera_server_exit_during_session_is_reported(self):
        self.camera_script = "import time; print('Running...', flush=True); time.sleep(1.5)"
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        self.assertTrue(wait_for(lambda: self.service.status()["camera_warning"]))
        status = self.service.status()
        self.assertIn("Camera server stopped", status["camera_warning"])
        self.assertTrue(status["running"])
        self.service.stop()
        self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
        self.assertIsNone(self.service.status()["camera_warning"])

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

    def test_ros2_head_camera_is_started_held_and_released(self):
        ros2 = FakeRos2Camera()
        self.service._ros2 = ros2
        self.use_ros2 = True
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        self.assertEqual(ros2.started_profiles, ["hand_rgb"])
        self.assertEqual(ros2.users, {"teleoperation"})
        self.service.stop()
        self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
        self.assertEqual(ros2.users, set())
        self.assertTrue(ros2.stopped)   # it was started for teleoperation only

    def test_running_ros2_camera_is_reused_and_left_running(self):
        ros2 = FakeRos2Camera(running=True)
        self.service._ros2 = ros2
        self.use_ros2 = True
        self.service.start("controller")
        self.assertTrue(wait_for(lambda: self.service.status()["phase"] == "ready"))
        self.assertEqual(ros2.started_profiles, [])
        self.service.stop()
        self.assertTrue(wait_for(lambda: not self.service.status()["running"], 20))
        self.assertFalse(ros2.stopped)

    def test_tracking_refused_before_ready(self):
        with self.assertRaises(TeleoperationStateError):
            self.service.begin_tracking()
        with self.assertRaises(TeleoperationStateError):
            self.service.stop()


class TeleoperationConfigTests(unittest.TestCase):
    def test_head_tracking_is_enabled_by_default_and_can_be_disabled(self):
        for setting, enabled in (("", True), ("0", False), ("1", True)):
            with self.subTest(setting=setting), patch.dict(os.environ, {"XR_TELEOP_HEAD_TRACKING": setting}):
                config = TeleoperationConfig()
                self.assertEqual(config.head_tracking, enabled)
                command = config.teleop_command("1.2.3.4")[-1]
                self.assertEqual("--head-tracking" in command, enabled)
                self.assertEqual("--no-head-tracking" in command, not enabled)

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

    def test_quest_stick_speeds_follow_the_console_buttons(self):
        from backend.shared.control import service as robot_control
        with patch.object(robot_control, "LINEAR_SPEED", 0.3), \
                patch.object(robot_control, "LATERAL_SPEED", 0.2), \
                patch.object(robot_control, "TURN_SPEED_RAD_S", 0.7):
            command = TeleoperationConfig().teleop_command("1.2.3.4")[-1]
        self.assertIn("--max-vx=0.3 --max-vy=0.2 --max-vyaw=0.7", command)
        command = TeleoperationConfig().teleop_command("1.2.3.4")[-1]
        self.assertIn(f"--max-vx={robot_control.LINEAR_SPEED:g} --max-vy={robot_control.LATERAL_SPEED:g} "
                      f"--max-vyaw={robot_control.TURN_SPEED_RAD_S:g}", command)

    def test_second_gripper_is_passed_only_when_it_answered(self):
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "enp4s0"}):
            config = TeleoperationConfig()
        self.assertNotIn("--second-gripper-id", config.teleop_command("192.168.0.53")[-1])
        config.second_gripper_available = True
        self.assertIn("--gripper-id=6 --second-gripper-id=4", config.teleop_command("192.168.0.53")[-1])
        self.assertEqual(config.grippers(), {"left": 4, "right": 6})
        self.assertIn("--id 4", config.gripper_status_command("4")[-1])
        with patch.dict(os.environ, {"XR_TELEOP_SECOND_GRIPPER_ID": "off"}):
            self.assertIsNone(TeleoperationConfig().second_gripper_id)

    def test_all_launch_paths_are_inside_the_project(self):
        project = str(Path(__file__).resolve().parents[3])
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "enp4s0"}):
            config = TeleoperationConfig()
        for path in (config.xr_root, config.teleop_dir, config.teleimager_dir,
                     config.teleimager_src, config.gripper_script, config.script):
            self.assertTrue(os.path.realpath(path).startswith(project + os.sep), path)
            self.assertTrue(os.path.exists(path), path)
        self.assertNotIn("xr_teleoperate/", " ".join(config.camera_command()))

    def test_gripper_check_uses_configured_port_and_id(self):
        with patch.dict(os.environ, {"XR_TELEOP_GRIPPER_PORT": "/dev/ttyCH343USB0", "XR_TELEOP_GRIPPER_ID": "7"}):
            command = TeleoperationConfig().gripper_status_command()[-1]
        self.assertIn("status --port /dev/ttyCH343USB0 --id 7", command)

    def test_camera_server_adds_rs_only_for_realsense_configs(self):
        config = TeleoperationConfig()
        # The shipped config reads the D415 colour stream from the ROS2 bridge.
        self.assertTrue(config.uses_ros2_camera())
        self.assertFalse(config.uses_realsense_sdk())
        self.assertNotIn("--rs", config.camera_command()[-1])
        with patch.object(TeleoperationConfig, "uses_realsense_sdk", return_value=True):
            self.assertTrue(config.camera_command()[-1].endswith("--rs"))

    def test_camera_choice_keeps_click_order_and_defaults_to_d415_and_gripper(self):
        self.assertEqual(validate_xr_cameras(None), ["d415", "gripper"])
        self.assertEqual(validate_xr_cameras([]), [])
        self.assertEqual(validate_xr_cameras(["gripper", "d415"]), ["gripper", "d415"])
        self.assertEqual(validate_xr_cameras(["robot"]), ["robot"])
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "enp4s0"}):
            config = TeleoperationConfig()
        self.assertIn("--xr-cameras=head_camera,right_wrist_camera", config.teleop_command("1.2.3.4")[-1])
        config.set_xr_cameras(["robot", "d415"])
        self.assertIn("--xr-cameras=robot_camera,head_camera", config.teleop_command("1.2.3.4")[-1])
        config.set_xr_cameras([])
        self.assertIn(" --xr-cameras= ", config.teleop_command("1.2.3.4")[-1])

    def test_session_config_enables_only_the_chosen_cameras(self):
        config = TeleoperationConfig()
        config.set_xr_cameras(["robot"])
        cameras = config.session_camera_config()
        enabled = {t for t, cfg in cameras.items() if isinstance(cfg, dict) and cfg.get("enable_zmq")}
        self.assertEqual(enabled, {"robot_camera"})
        self.assertEqual(cameras["robot_camera"]["type"], "rtp")
        # The D415 is not chosen, so the ROS2 camera is not started for this session.
        self.assertFalse(config.uses_ros2_camera())
        config.set_xr_cameras(["gripper"])
        self.assertEqual({t for t, c in config.session_camera_config().items()
                          if isinstance(c, dict) and c.get("enable_zmq")}, {"right_wrist_camera"})
        config.set_xr_cameras(["d415", "gripper"])
        self.assertTrue(config.uses_ros2_camera())
        path = config.write_session_camera_config()
        try:
            self.assertTrue(os.path.isfile(path))
        finally:
            config.remove_session_camera_config()
        self.assertFalse(os.path.exists(path))

    def test_unreadable_gripper_port_reports_dialout(self):
        with patch.dict(os.environ, {"XR_TELEOP_NETWORK_INTERFACE": "x", "XR_TELEOP_GRIPPER_PORT": "/dev/fake"}), \
             patch("os.path.isfile", return_value=True), patch("os.path.isdir", return_value=True), \
             patch("os.path.exists", return_value=True), patch("os.access", return_value=False):
            with self.assertRaisesRegex(TeleoperationError, "dialout"):
                TeleoperationConfig().validate()

    def test_head_pose_is_bounded(self):
        with patch.dict(os.environ, {"XR_TELEOP_HEAD_POSE": "0.9 0", "XR_TELEOP_NETWORK_INTERFACE": "x"}), \
             patch("os.path.isfile", return_value=True), patch("os.path.isdir", return_value=True), \
             patch("os.path.exists", return_value=True), patch("os.access", return_value=True):
            with self.assertRaisesRegex(TeleoperationError, "0.62832 rad"):
                TeleoperationConfig().validate()
            os.environ["XR_TELEOP_HEAD_POSE"] = "-0.62832 2.0071"
            TeleoperationConfig().validate()
            os.environ["XR_TELEOP_HEAD_POSE"] = "0 -2.008"
            with self.assertRaisesRegex(TeleoperationError, "2.0071 rad"):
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

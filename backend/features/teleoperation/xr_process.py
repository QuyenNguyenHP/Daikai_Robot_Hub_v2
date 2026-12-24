"""Quest process configuration, camera selection and command construction."""
from __future__ import annotations

import fcntl
import os
import shlex
import socket
import struct
import typing as _typing38
from typing import Dict, List, Literal, Optional

from backend.core.errors import TeleoperationError
from backend.core.paths import PROJECT_ROOT as _ROOT
from xr_teleop.teleop.utils.head_tracking import validate_head_pose

InputMode = Literal["hand", "controller"]

# Quest view choices -> camera topic in cam_config_server.yaml ("gripper" follows the gripper side).
XR_CAMERAS = ("d415", "gripper", "robot")
DEFAULT_XR_CAMERAS = ("d415", "gripper")
XR_CAMERA_LABELS = {"d415": "D415 head camera", "gripper": "Gripper camera", "robot": "R1 built-in camera"}


PROJECT_ROOT = str(_ROOT)


def _env(name: str, default: str) -> str:
    value = os.environ.get(name, "").strip()
    return value or default


def interface_ipv4(interface: str) -> Optional[str]:
    """Return the IPv4 address of a network interface, or None."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        packed = struct.pack("256s", interface[:15].encode())
        address = fcntl.ioctl(sock.fileno(), 0x8915, packed)[20:24]  # SIOCGIFADDR
        return socket.inet_ntoa(address)
    except OSError:
        return None
    finally:
        sock.close()


def _first_existing(paths: _typing38.Iterable[str], default: str) -> str:
    for path in paths:
        if os.path.exists(path):
            return path
    return default


def _wireless_interface_with_ipv4(default: str) -> str:
    """First Wi-Fi interface that has an IPv4 address (wlan0 on the Jetson)."""
    try:
        names = sorted(os.listdir("/sys/class/net"))
    except OSError:
        return default
    for name in names:
        if os.path.isdir(f"/sys/class/net/{name}/wireless") and interface_ipv4(name):
            return name
    return default


class TeleoperationRequestError(TeleoperationError):
    """The request itself is invalid (HTTP 400)."""


def validate_xr_cameras(cameras: Optional[_typing38.Sequence[str]]) -> List[str]:
    """Up to two different cameras from XR_CAMERAS, in selection order."""
    chosen = list(DEFAULT_XR_CAMERAS) if cameras is None else [str(c) for c in cameras]
    if len(chosen) > 2:
        raise TeleoperationRequestError("Choose at most two cameras for the Quest view.")
    if len(set(chosen)) != len(chosen):
        raise TeleoperationRequestError("Choose each camera only once for the Quest view.")
    unknown = [c for c in chosen if c not in XR_CAMERAS]
    if unknown:
        raise TeleoperationRequestError(f"Unknown camera {unknown[0]!r}; choose from {', '.join(XR_CAMERAS)}.")
    return chosen


class TeleoperationConfig:
    """Launcher settings. Each value can be overridden by an environment
    variable; otherwise it is detected so the same code runs on the Jetson
    (env ``tv``, ``wlan0``, CH343 vendor driver) and on a PC
    (env ``xr_teleoperate``, ``wlp3s0``, ``cdc_acm``)."""

    GRIPPER_PORTS = ("/dev/ttyCH343USB0", "/dev/ttyACM0")
    CONDA_ENVS = ("tv", "xr_teleoperate")

    def __init__(self, network_interface: Optional[str] = None) -> None:
        # Scripts, modules and robot assets all live in this repository.
        self.xr_root = os.path.join(PROJECT_ROOT, "xr_teleop")
        self.conda_setup = _env(
            "XR_TELEOP_CONDA_SETUP",
            os.path.expanduser("~/miniconda3/etc/profile.d/conda.sh"),
        )
        conda_envs_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(self.conda_setup))), "envs"
        )
        self.conda_env = _env("XR_TELEOP_CONDA_ENV", os.path.basename(_first_existing(
            (os.path.join(conda_envs_dir, name) for name in self.CONDA_ENVS), self.CONDA_ENVS[0]
        )))
        self.network_interface = _env(
            "XR_TELEOP_NETWORK_INTERFACE",
            network_interface or os.environ.get("UNITREE_NETWORK_INTERFACE", ""),
        )
        self.wifi_interface = _env("XR_TELEOP_WIFI_INTERFACE", _wireless_interface_with_ipv4("wlan0"))
        # Neutral head pose: motor 29 (pitch), motor 30 (yaw), rad.
        self.head_pose = _env("XR_TELEOP_HEAD_POSE", "0.0135 0.1204").split()
        self.head_tracking = _env("XR_TELEOP_HEAD_TRACKING", "1") == "1"
        self.gripper_port = _env(
            "XR_TELEOP_GRIPPER_PORT", _first_existing(self.GRIPPER_PORTS, self.GRIPPER_PORTS[0])
        )
        self.gripper_side = _env("XR_TELEOP_GRIPPER_SIDE", "right")
        self.gripper_id = _env("XR_TELEOP_GRIPPER_ID", "6")
        # Optional gripper on the other arm, same serial bus. "off" disables it.
        second_id = _env("XR_TELEOP_SECOND_GRIPPER_ID", "4")
        self.second_gripper_id: Optional[str] = None if second_id.lower() in {"off", "none"} else second_id
        self.second_gripper_available = False  # set by the launch-time status check
        self.xr_cameras: List[str] = list(DEFAULT_XR_CAMERAS)  # Quest view, left to right
        self.session_camera_config_path: Optional[str] = None  # written by write_session_camera_config()
        self.script = os.path.join(PROJECT_ROOT, "reference_script", "teleop_hand_and_arm.py")

    @property
    def conda_env_dir(self) -> str:
        conda_root = os.path.dirname(os.path.dirname(os.path.dirname(self.conda_setup)))
        return os.path.join(conda_root, "envs", self.conda_env)

    @property
    def teleop_dir(self) -> str:
        return os.path.join(self.xr_root, "teleop")

    @property
    def teleimager_dir(self) -> str:
        return os.path.join(self.teleop_dir, "teleimager")

    @property
    def gripper_script(self) -> str:
        return os.path.join(PROJECT_ROOT, "reference_script", "gripper.py")

    @property
    def teleimager_src(self) -> str:
        return os.path.join(self.teleimager_dir, "src")

    @property
    def camera_config_path(self) -> str:
        return os.path.join(self.teleimager_dir, "cam_config_server.yaml")

    def set_xr_cameras(self, cameras: Optional[_typing38.Sequence[str]]) -> None:
        """Choose up to two cameras for the Quest view, left to right."""
        self.xr_cameras = validate_xr_cameras(cameras)

    def camera_topic(self, camera: str) -> str:
        return {"d415": "head_camera", "gripper": f"{self.gripper_side}_wrist_camera",
                "robot": "robot_camera"}[camera]

    def xr_camera_topics(self) -> List[str]:
        return [self.camera_topic(camera) for camera in self.xr_cameras]

    def session_camera_config(self) -> Dict[str, object]:
        """cam_config_server.yaml with only the chosen cameras enabled (over zmq)."""
        import yaml
        try:
            with open(self.camera_config_path) as handle:
                cameras = yaml.safe_load(handle) or {}
        except Exception as exc:
            raise TeleoperationError(f"Camera config could not be read: {exc}") from exc
        chosen = set(self.xr_camera_topics())
        missing = sorted(chosen - {t for t, cfg in cameras.items() if isinstance(cfg, dict)})
        if missing:
            raise TeleoperationError(f"Camera {missing[0]} is not defined in {self.camera_config_path}.")
        for topic, cfg in cameras.items():
            if isinstance(cfg, dict) and "enable_zmq" in cfg:
                cfg["enable_zmq"] = topic in chosen
                cfg["enable_webrtc"] = False
                if cfg.get("pip_source") and cfg["pip_source"] not in chosen:
                    cfg["pip_source"] = None
        return cameras

    def write_session_camera_config(self) -> str:
        import tempfile

        import yaml
        cameras = self.session_camera_config()
        handle, path = tempfile.mkstemp(prefix="robot_hub_teleop_cameras_", suffix=".yaml")
        with os.fdopen(handle, "w") as out:
            yaml.safe_dump(cameras, out, sort_keys=False)
        self.session_camera_config_path = path
        return path

    def remove_session_camera_config(self) -> None:
        path, self.session_camera_config_path = self.session_camera_config_path, None
        if path:
            try:
                os.unlink(path)
            except OSError:
                pass

    def _enabled_camera_types(self) -> Dict[str, str]:
        """{camera topic: type} for the cameras this session serves."""
        try:
            cameras = self.session_camera_config()
        except Exception:
            return {}
        return {
            topic: str(cfg.get("type", "")).lower()
            for topic, cfg in cameras.items()
            if isinstance(cfg, dict) and (cfg.get("enable_zmq") or cfg.get("enable_webrtc"))
        }

    def uses_realsense_sdk(self) -> bool:
        """True when an enabled camera has type realsense (needs --rs)."""
        return "realsense" in self._enabled_camera_types().values()

    def uses_ros2_camera(self) -> bool:
        """True when an enabled camera reads the Robot Hub ROS2 bridge frame."""
        return "ros2" in self._enabled_camera_types().values()

    def validate(self) -> None:
        checks = (
            (os.path.isfile(self.conda_setup), f"Conda setup script was not found: {self.conda_setup}"),
            (os.path.isdir(self.conda_env_dir), f"Conda environment was not found: {self.conda_env_dir}"),
            (os.path.isdir(self.teleop_dir), f"Project xr_teleop was not found: {self.teleop_dir}"),
            (not self.xr_cameras or os.path.isfile(self.camera_config_path),
             f"Camera config was not found in {self.teleimager_dir}"),
            (os.path.isfile(self.gripper_script), f"Gripper script was not found: {self.gripper_script}"),
            (os.path.isfile(self.script), f"Project teleoperation script was not found: {self.script}"),
            (bool(self.network_interface), "No robot network interface: start the backend with one, e.g. enp4s0."),
            (self.gripper_side in {"left", "right"}, "XR_TELEOP_GRIPPER_SIDE must be left or right."),
            (self.gripper_id.isdigit(), "XR_TELEOP_GRIPPER_ID must be a servo id."),
            (self.second_gripper_id is None or (self.second_gripper_id.isdigit()
                                                and self.second_gripper_id != self.gripper_id),
             "XR_TELEOP_SECOND_GRIPPER_ID must be another servo id, or off."),
        )
        for ok, message in checks:
            if not ok:
                raise TeleoperationError(message)
        if not os.path.exists(self.gripper_port):
            raise TeleoperationError(
                f"Gripper serial port {self.gripper_port} was not found: is the servo bus adapter plugged in?"
            )
        if not os.access(self.gripper_port, os.R_OK | os.W_OK):
            raise TeleoperationError(
                f"No permission to open {self.gripper_port}: add this user to the dialout group "
                "(sudo usermod -aG dialout $USER), then log in again and restart the backend."
            )
        try:
            pitch, yaw = (float(value) for value in self.head_pose)
        except ValueError as exc:
            raise TeleoperationError("XR_TELEOP_HEAD_POSE must be two numbers: PITCH YAW (rad).") from exc
        try:
            validate_head_pose(pitch, yaw)
        except ValueError as exc:
            raise TeleoperationError(f"XR_TELEOP_HEAD_POSE: {exc}") from exc

    def shell(self, command: str) -> List[str]:
        return [
            "/bin/bash",
            "-c",
            f"source {shlex.quote(self.conda_setup)} && "
            f"conda activate {shlex.quote(self.conda_env)} && exec {command}",
        ]

    @property
    def second_gripper_side(self) -> str:
        return "left" if self.gripper_side == "right" else "right"

    def grippers(self) -> Dict[str, Optional[int]]:
        """Servo id per side in this session; None when that side has no gripper."""
        result: Dict[str, Optional[int]] = {"left": None, "right": None}
        result[self.gripper_side] = int(self.gripper_id)
        if self.second_gripper_id and self.second_gripper_available:
            result[self.second_gripper_side] = int(self.second_gripper_id)
        return result

    def gripper_status_command(self, servo_id: Optional[str] = None) -> List[str]:
        return self.shell(
            f"python {shlex.quote(self.gripper_script)} status "
            f"--port {shlex.quote(self.gripper_port)} --id {shlex.quote(servo_id or self.gripper_id)}"
        )

    def camera_command(self) -> List[str]:
        # Run the project's teleimager copy, not the Conda env's installed one.
        # --rs (RealSense SDK) only when the config uses it; on the Jetson the
        # D415 colour stream is read as a plain UVC camera through OpenCV.
        return self.shell(
            f"env PYTHONPATH={shlex.quote(self.teleimager_src)} "
            "python -m teleimager.image_server" + (" --rs" if self.uses_realsense_sdk() else "")
        )

    @staticmethod
    def locomotion_speed_args() -> List[str]:
        """Quest stick top speeds: the same values as the Console movement buttons."""
        from backend.shared.control.service import (
            LATERAL_SPEED,
            LINEAR_SPEED,
            TURN_SPEED_RAD_S,
        )
        return [f"--max-vx={LINEAR_SPEED:g}", f"--max-vy={LATERAL_SPEED:g}",
                f"--max-vyaw={TURN_SPEED_RAD_S:g}"]

    def teleop_command(self, xr_ip: str) -> List[str]:
        # R1_A5 + ST3215, controller input, immersive view, locomotion mode and
        # IPC control are fixed in the script itself.
        args = [
            "python", self.script,
            f"--gripper-side={self.gripper_side}",
            f"--gripper-port={self.gripper_port}",
            f"--gripper-id={self.gripper_id}",
            *([f"--second-gripper-id={self.second_gripper_id}"]
              if self.second_gripper_id and self.second_gripper_available else []),
            "--head-pose", *self.head_pose,
            "--head-tracking" if self.head_tracking else "--no-head-tracking",
            f"--network-interface={self.network_interface}",
            f"--img-server-ip={xr_ip}",
            f"--xr-cameras={','.join(self.xr_camera_topics())}",
            *self.locomotion_speed_args(),
        ]
        return self.shell(" ".join(shlex.quote(arg) for arg in args))

"""Manage the Quest 3 XR teleoperation session (R1_A5 + ST3215 gripper + D415).

Equivalent of ``xr_teleoperate/run_r1_quest.sh --walk`` launched from the web UI,
self-contained: every script, module and robot asset it runs is in this
repository (``reference_script/`` and ``xr_teleop/``). It runs
in locomotion (motion) mode: the robot stays in firmware FSM 811 and the arms
are blended in through ``arm_sdk``. Debug mode is never entered.

A session has three steps, run in a background thread so the HTTP request and
the motion-start lock are never held for the camera warm-up:

1. ``gripper.py status`` checks that the ST3215 servos answer: the right gripper
   (ID 6) is required; the left gripper (ID 4) is used only if it answers.
2. If cameras are selected, ``python -m teleimager.image_server`` serves them
   from a per-session copy of ``cam_config_server.yaml``.
3. ``reference_script/teleop_hand_and_arm.py`` receives Quest poses and waits for
   CMD_START from the web UI. It shows up to two feeds in selection order.
"""

from __future__ import annotations

import fcntl
import os
import shlex
import signal
import socket
import struct
import subprocess
import threading
import time
import typing as _typing38
import uuid
from collections import deque
from datetime import datetime, timezone
from typing import Dict, List, Literal, Optional

from xr_teleop.teleop.utils.head_tracking import validate_head_pose


InputMode = Literal["hand", "controller"]

# Quest view choices -> camera topic in cam_config_server.yaml ("gripper" follows the gripper side).
XR_CAMERAS = ("d415", "gripper", "robot")
DEFAULT_XR_CAMERAS = ("d415", "gripper")
XR_CAMERA_LABELS = {"d415": "D415 head camera", "gripper": "Gripper camera", "robot": "R1 built-in camera"}

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class TeleoperationError(RuntimeError):
    """Raised when the teleoperation process cannot be managed."""


class TeleoperationStateError(TeleoperationError):
    """Raised when a start/stop request conflicts with the current state."""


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
        from backend.robot_control import LATERAL_SPEED, LINEAR_SPEED, TURN_SPEED_RAD_S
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


class RobotTeleoperationService:
    """Run one Quest teleoperation session and expose its status."""

    GRIPPER_TIMEOUT_S = 10.0
    GRIPPER_ATTEMPTS = 2        # status reads per servo before it counts as missing (read-only)
    GRIPPER_RETRY_DELAY_S = 0.5
    CAMERA_TIMEOUT_S = 25.0  # the R1 RTSP camera alone takes about 5-10 s to its first frame
    CAMERA_READY_TEXT = "Running..."
    CAMERA_UNAVAILABLE_TEXT = "CAMERA_UNAVAILABLE"
    STOP_GRACE_S = 15.0  # arms go home and arm_sdk is released before exit
    IPC_TIMEOUT_S = 120.0  # controller init (head/waist pose, IK warm-up)
    IPC_DATA = "ipc://@xr_teleoperate_data.ipc"
    IPC_HEARTBEAT = "ipc://@xr_teleoperate_hb.ipc"

    ROS2_USER = "teleoperation"
    ROS2_PROFILE = "hand_rgb"  # colour only, 640x480 @ 30 FPS
    ROS2_TIMEOUT_S = 20.0

    def __init__(self, network_interface: Optional[str] = None, ros2_camera=None) -> None:
        self._network_interface = network_interface
        self._ros2 = ros2_camera
        self._ros2_acquired = False
        self._ros2_started = False
        self._lock = threading.Lock()
        self._output: _typing38.Deque[str] = deque(maxlen=300)
        self._process: Optional[subprocess.Popen] = None
        self._camera: Optional[subprocess.Popen] = None
        self._camera_ready = threading.Event()
        self._cancel = threading.Event()
        self._phase = "idle"  # idle|checking_gripper|starting_camera|launching|ready|stopping
        self._error: Optional[str] = None
        self._started_at: Optional[str] = None
        self._input_mode: Optional[InputMode] = None
        self._quest_url: Optional[str] = None
        self._config: Optional[TeleoperationConfig] = None
        self._tracking = False
        self._exit_code: Optional[int] = None
        self._stop_requested_at: Optional[float] = None
        self._gripper_warning: Optional[str] = None
        self._camera_warnings: List[str] = []

    # ----- status -------------------------------------------------------
    @staticmethod
    def _alive(process: Optional[subprocess.Popen]) -> bool:
        return process is not None and process.poll() is None

    def _active(self) -> bool:
        return self._phase != "idle"

    def status(self) -> Dict[str, object]:
        with self._lock:
            running = self._active()
            teleop_alive = self._alive(self._process)
            config = self._config
            return {
                "running": running,
                "phase": self._phase,
                "pid": self._process.pid if teleop_alive and self._process else None,
                "camera_running": self._alive(self._camera),
                "input_mode": self._input_mode,
                "started_at": self._started_at,
                "exit_code": None if running else self._exit_code,
                "error": self._error,
                "quest_url": self._quest_url,
                "output": list(self._output),
                "motion": True,
                "tracking": running and self._tracking,
                "stopping": self._phase == "stopping",
                "gripper_warning": self._gripper_warning if running else None,
                "camera_warning": " ".join(self._camera_warnings) if running and self._camera_warnings else None,
                "config": None if config is None else {
                    "arm": "R1_A5",
                    "end_effector": "ST3215 " + ", ".join(
                        f"{side} ID {servo_id}" for side, servo_id in config.grippers().items() if servo_id is not None
                    ) + f" ({config.gripper_port})",
                    "grippers": config.grippers(),
                    "display_mode": "immersive" if config.xr_cameras else "pass-through",
                    "network_interface": config.network_interface,
                    "wifi_interface": config.wifi_interface,
                    "head_pose": " ".join(config.head_pose),
                    "head_tracking": config.head_tracking,
                    "xr_cameras": list(config.xr_cameras),
                },
            }

    def _log(self, line: str) -> None:
        with self._lock:
            self._output.append(line)

    # ----- IPC to the teleop process -----------------------------------
    def _ipc_command(self, command: str, timeout_seconds: float = 1.0,
                     payload: Optional[Dict[str, object]] = None) -> Optional[object]:
        try:
            import zmq
        except ImportError as exc:
            raise TeleoperationError(
                "pyzmq is required for frontend teleoperation controls."
            ) from exc

        context = zmq.Context()
        sock = context.socket(zmq.REQ)
        sock.setsockopt(zmq.LINGER, 0)
        sock.connect(self.IPC_DATA)
        request_id = str(uuid.uuid4())
        try:
            sock.send_json({**(payload or {}), "reqid": request_id, "cmd": command})
            if not sock.poll(round(timeout_seconds * 1000)):
                raise TeleoperationError(
                    "Teleoperation control is not ready yet. Try again shortly."
                )
            reply = sock.recv_json()
            if reply.get("status") != "ok" or reply.get("repid") != request_id:
                raise TeleoperationError(
                    f"Teleoperation rejected {command}: {reply.get('msg', 'unknown error')}"
                )
            return reply.get("data")
        except TeleoperationError:
            raise
        except Exception as exc:
            raise TeleoperationError(
                f"Could not send teleoperation command {command}: {exc}"
            ) from exc
        finally:
            sock.close()
            context.term()

    # ----- subprocess helpers ------------------------------------------
    def _read_output(self, process: subprocess.Popen, prefix: str) -> None:
        if process.stdout is None:
            return
        with process.stdout as output:
            for line in output:
                line = line.rstrip()
                if prefix == "camera" and self.CAMERA_READY_TEXT in line:
                    self._camera_ready.set()
                if prefix == "camera" and line.startswith(self.CAMERA_UNAVAILABLE_TEXT):
                    self._camera_warning(f"Camera {line[len(self.CAMERA_UNAVAILABLE_TEXT):].strip()}.")
                self._log(f"[{prefix}] {line}")
        if prefix == "camera" and self._camera_ready.is_set():
            code = process.wait()
            with self._lock:
                unexpected = self._active() and not self._cancel.is_set()
            if unexpected:
                self._log(f"[hub] Camera server stopped (code {code}): the headset gets no camera image.")
                self._camera_warning("Camera server stopped: the headset gets no camera image. "
                                     "Stop and launch teleoperation again.")

    def _camera_warning(self, text: str) -> None:
        with self._lock:
            if text not in self._camera_warnings:
                self._camera_warnings.append(text)

    def _spawn(self, command: List[str], cwd: str, prefix: str,
               env: Optional[Dict[str, str]] = None) -> subprocess.Popen:
        process = subprocess.Popen(
            command,
            cwd=cwd,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        threading.Thread(
            target=self._read_output,
            args=(process, prefix),
            name=f"teleoperation-{prefix}-output",
            daemon=True,
        ).start()
        return process

    @staticmethod
    def _terminate(process: Optional[subprocess.Popen], first_signal: int, grace_s: float) -> None:
        """Signal a process group, escalating to SIGTERM/SIGKILL if it lingers."""
        if process is None or process.poll() is not None:
            return
        for sig, wait_s in ((first_signal, grace_s), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                return
            try:
                process.wait(timeout=wait_s)
                return
            except subprocess.TimeoutExpired:
                continue

    # ----- session lifecycle -------------------------------------------
    def start(self, input_mode: InputMode,
              cameras: Optional[_typing38.Sequence[str]] = None) -> Dict[str, object]:
        if input_mode != "controller":
            # R1 walk/manipulation (--motion) is driven by the Quest controllers:
            # sticks walk, X toggles WALK <-> MANIPULATION, A quits.
            raise TeleoperationError("Locomotion-mode teleoperation requires controller input.")

        config = TeleoperationConfig(self._network_interface)
        config.set_xr_cameras(cameras)
        with self._lock:
            if self._active():
                raise TeleoperationStateError("Teleoperation is already running.")
            config.validate()
            xr_ip = interface_ipv4(config.wifi_interface)
            if not xr_ip:
                raise TeleoperationError(
                    f"No IPv4 address on Wi-Fi interface {config.wifi_interface}; "
                    "the Quest cannot connect. Set XR_TELEOP_WIFI_INTERFACE if it differs."
                )
            self._output.clear()
            self._config = config
            self._input_mode = input_mode
            self._quest_url = f"https://{xr_ip}:8012/?ws=wss://{xr_ip}:8012"
            self._started_at = datetime.now(timezone.utc).isoformat()
            self._error = None
            self._exit_code = None
            self._tracking = False
            self._process = None
            self._camera = None
            self._camera_ready.clear()
            self._cancel.clear()
            self._stop_requested_at = None
            self._gripper_warning = None
            self._camera_warnings = []
            self._phase = "checking_gripper"

        threading.Thread(
            target=self._run_session,
            args=(config, input_mode, xr_ip),
            name="teleoperation-session",
            daemon=True,
        ).start()
        return self.status()

    def _set_phase(self, phase: str) -> bool:
        """Advance the phase unless a stop was requested meanwhile."""
        with self._lock:
            if self._cancel.is_set():
                return False
            self._phase = phase
            return True

    def _run_session(self, config: TeleoperationConfig, input_mode: InputMode, xr_ip: str) -> None:
        try:
            self._check_gripper(config)
            if config.xr_cameras:
                if not self._set_phase("starting_camera"):
                    return
                self._start_camera(config)
            if not self._set_phase("launching"):
                return
            with self._lock:
                if self._cancel.is_set():
                    return
                self._process = self._spawn(
                    config.teleop_command(xr_ip), config.teleop_dir, "teleop"
                )
                process = self._process
            self._log(f"[hub] Quest 3: open {self._quest_url}, accept the certificate, Enter VR.")
            self._wait_for_ipc(process)
            if not self._set_phase("ready"):
                return  # stop requested while launching: cleanup sends SIGINT
            self._log(
                "[hub] Teleoperation ready: press 'Start robot tracking'. Starts in WALK "
                "(left stick move, right stick turn); X toggles MANIPULATION; A quits."
            )
            code = self._wait_for_exit(process)
            if code is None:
                return  # did not exit after CMD_STOP: cleanup escalates signals
            self._log(f"[hub] Teleoperation process exited with code {code}.")
            with self._lock:
                self._exit_code = code
                if code not in (0, None) and not self._cancel.is_set():
                    self._error = f"Teleoperation process exited with code {code}."
        except TeleoperationError as error:
            self._log(f"[hub] {error}")
            with self._lock:
                self._error = str(error)
        except Exception as error:  # keep the session thread from dying silently
            self._log(f"[hub] Unexpected launcher error: {error}")
            with self._lock:
                self._error = f"Unexpected launcher error: {error}"
        finally:
            self._finish_session()

    def _gripper_status_once(self, config: TeleoperationConfig, servo_id: str) -> Optional[str]:
        """Read one servo's status (read-only). Return None when it answers, else the reason."""
        try:
            result = subprocess.run(
                config.gripper_status_command(servo_id),
                cwd=config.xr_root,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                text=True,
                timeout=self.GRIPPER_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            return f"status check timed out after {self.GRIPPER_TIMEOUT_S:g} s"
        lines = [line for line in result.stdout.splitlines() if line.strip()]
        for line in lines[-8:]:
            self._log(f"[gripper] {line}")
        if result.returncode == 0:
            return None
        return f"exit code {result.returncode}: {lines[-1] if lines else 'no output'}"

    def _gripper_failure(self, config: TeleoperationConfig, servo_id: str) -> Optional[str]:
        """Status-read a servo, once more after a short pause if needed. None = answers."""
        reason = None
        for attempt in range(1, self.GRIPPER_ATTEMPTS + 1):
            if self._cancel.is_set():
                return reason or "launch cancelled"
            reason = self._gripper_status_once(config, servo_id)
            if reason is None:
                return None
            self._log(f"[hub] Gripper ID {servo_id} status read {attempt}/{self.GRIPPER_ATTEMPTS} failed: {reason}")
            if attempt < self.GRIPPER_ATTEMPTS:
                time.sleep(self.GRIPPER_RETRY_DELAY_S)
        return reason

    def _check_gripper(self, config: TeleoperationConfig) -> None:
        self._log(f"[hub] Checking ST3215 {config.gripper_side} gripper (ID {config.gripper_id}) "
                  f"on {config.gripper_port}...")
        reason = self._gripper_failure(config, config.gripper_id)
        if reason is not None:
            raise TeleoperationError(
                f"Gripper servo ID {config.gripper_id} not responding on {config.gripper_port} "
                f"(12 V power?): {reason}"
            )
        self._log("[hub] Gripper OK.")
        config.second_gripper_available = False
        if not config.second_gripper_id or self._cancel.is_set():
            return
        side = config.second_gripper_side
        self._log(f"[hub] Checking ST3215 {side} gripper (ID {config.second_gripper_id})...")
        reason = self._gripper_failure(config, config.second_gripper_id)
        if reason is None:
            config.second_gripper_available = True
            self._log(f"[hub] {side.capitalize()} gripper OK.")
            return
        warning = (f"The {side} gripper (ID {config.second_gripper_id}) is not responding ({reason}); "
                   f"teleoperation continues with the {config.gripper_side} gripper only.")
        self._log(f"[hub] {warning}")
        with self._lock:
            self._gripper_warning = warning

    def _attach_ros2_camera(self) -> str:
        """Start (if needed) and hold the ROS2 RealSense camera; return its frame path."""
        if self._ros2 is None:
            raise TeleoperationError("The head camera is configured as ros2, but the ROS2 camera service is unavailable.")
        from backend.ros2_camera import Ros2CameraError
        try:
            status = self._ros2.status()
            if not status.get("running"):
                self._log(f"[hub] Starting ROS2 RealSense camera (profile {self.ROS2_PROFILE})...")
                self._ros2.start(profile=self.ROS2_PROFILE)
                with self._lock:
                    self._ros2_started = True
            else:
                self._log(f"[hub] Using the running ROS2 camera (profile {status.get('camera_profile')}).")
            self._ros2.acquire(self.ROS2_USER)
            with self._lock:
                self._ros2_acquired = True
            frame_path = str(self._ros2.frame_path())
        except Ros2CameraError as exc:
            raise TeleoperationError(f"ROS2 camera: {exc}") from exc
        deadline = time.monotonic() + self.ROS2_TIMEOUT_S
        while time.monotonic() < deadline and not self._cancel.is_set():
            status = self._ros2.status()
            if status.get("connected"):
                self._log("[hub] ROS2 colour frames are arriving.")
                return frame_path
            if not status.get("running"):
                raise TeleoperationError(f"ROS2 camera stopped: {status.get('error') or 'see the ROS2 camera log'}")
            time.sleep(0.2)
        if not self._cancel.is_set():
            raise TeleoperationError(
                f"No ROS2 colour frames within {self.ROS2_TIMEOUT_S:.0f} s: "
                f"{self._ros2.status().get('error') or 'is the D415 connected to the Jetson?'}"
            )
        return frame_path

    def _detach_ros2_camera(self) -> None:
        with self._lock:
            acquired, started = self._ros2_acquired, self._ros2_started
            self._ros2_acquired = self._ros2_started = False
        if self._ros2 is None or not (acquired or started):
            return
        if acquired:
            self._ros2.release(self.ROS2_USER)
        if started:
            try:
                if not self._ros2.status().get("users"):
                    self._ros2.stop()
                    self._log("[hub] ROS2 camera stopped (it was started for teleoperation).")
            except Exception as exc:
                self._log(f"[hub] ROS2 camera left running: {exc}")

    def _start_camera(self, config: TeleoperationConfig) -> None:
        env = dict(os.environ, TELEIMAGER_CONFIG=config.write_session_camera_config())
        if config.uses_ros2_camera():
            frame_path = self._attach_ros2_camera()
            if self._cancel.is_set():
                return
            env["R1_ROS2_FRAME_PATH"] = frame_path
        names = " | ".join(XR_CAMERA_LABELS[camera] for camera in config.xr_cameras)
        self._log(f"[hub] Starting camera server for the Quest view: {names}...")
        with self._lock:
            if self._cancel.is_set():
                return
            self._camera = self._spawn(config.camera_command(), config.teleimager_dir, "camera", env)
            camera = self._camera
        deadline = time.monotonic() + self.CAMERA_TIMEOUT_S
        while time.monotonic() < deadline:
            if self._camera_ready.wait(timeout=0.2):
                self._log("[hub] Camera server running.")
                return
            if self._cancel.is_set():
                return
            if camera.poll() is not None:
                raise TeleoperationError(
                    f"Camera server exited with code {camera.returncode}; see the log."
                )
        raise TeleoperationError(f"Camera server did not report ready within {self.CAMERA_TIMEOUT_S:.0f} s.")

    def _wait_for_ipc(self, process: subprocess.Popen) -> None:
        """Wait until the teleop IPC server answers, without sending a command."""
        try:
            import zmq
        except ImportError as exc:
            raise TeleoperationError("pyzmq is required for teleoperation controls.") from exc
        deadline = time.monotonic() + self.IPC_TIMEOUT_S
        while time.monotonic() < deadline and not self._cancel.is_set():
            if process.poll() is not None:
                return
            context = zmq.Context()
            sock = context.socket(zmq.SUB)
            sock.setsockopt(zmq.LINGER, 0)
            sock.setsockopt_string(zmq.SUBSCRIBE, "")
            sock.connect(self.IPC_HEARTBEAT)
            try:
                if sock.poll(1000):
                    return
            finally:
                sock.close()
                context.term()
        if not self._cancel.is_set() and process.poll() is None:
            self._log("[hub] No IPC heartbeat yet; tracking may not be ready.")

    def _wait_for_exit(self, process: subprocess.Popen) -> Optional[int]:
        """Wait for the teleop to exit; give up STOP_GRACE_S after a stop request."""
        while True:
            try:
                return process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                pass
            with self._lock:
                stop_requested_at = self._stop_requested_at
            if stop_requested_at is not None and time.monotonic() - stop_requested_at > self.STOP_GRACE_S:
                self._log("[hub] Teleoperation did not exit after CMD_STOP; sending SIGINT.")
                return None

    def _finish_session(self) -> None:
        """Stop whatever is still running and return to idle."""
        with self._lock:
            process, camera = self._process, self._camera
        self._terminate(process, signal.SIGINT, 12.0)
        self._terminate(camera, signal.SIGINT, 5.0)
        self._detach_ros2_camera()
        with self._lock:
            config = self._config
        if config is not None:
            config.remove_session_camera_config()
        with self._lock:
            if process is not None and process.poll() is not None:
                self._exit_code = process.returncode
            self._phase = "idle"
            self._tracking = False
        self._log("[hub] Session closed.")

    def begin_tracking(self) -> Dict[str, object]:
        with self._lock:
            if not self._alive(self._process):
                raise TeleoperationStateError("Launch teleoperation before tracking.")
            if self._phase == "stopping":
                raise TeleoperationStateError("Teleoperation is stopping.")
            if self._phase != "ready":
                raise TeleoperationStateError("Teleoperation is still starting.")
            if self._tracking:
                raise TeleoperationStateError("Robot tracking is already active.")
        self._ipc_command("CMD_START")
        with self._lock:
            self._tracking = True
        return self.status()

    def gripper(self, side: str, action: str, opening_percent: Optional[float] = None) -> Dict[str, object]:
        """Move or read a gripper through the running teleop process, which owns the
        serial bus. The command holds until that side's Quest trigger moves."""
        from backend.robot_gripper import target_position

        target = target_position(action, opening_percent, side)  # ValueError for bad input
        with self._lock:
            if not self._active():
                raise TeleoperationStateError("Teleoperation is not running.")
            if self._phase != "ready" or not self._alive(self._process):
                raise TeleoperationStateError(
                    "Teleoperation is starting or stopping and owns the gripper bus. Try again shortly."
                )
            config = self._config
        if config is not None and config.grippers().get(side) is None:
            raise TeleoperationStateError(f"The {side} gripper is not available in this teleoperation session.")
        payload: Dict[str, object] = {"side": side, "action": "status" if target is None else "move"}
        if target is not None:
            payload["position"] = target
        data = self._ipc_command("CMD_GRIPPER", payload=payload)
        if not isinstance(data, dict):
            raise TeleoperationError("Teleoperation returned no gripper state.")
        return data

    def stop(self) -> Dict[str, object]:
        with self._lock:
            if not self._active():
                raise TeleoperationStateError("Teleoperation is not running.")
            if self._phase == "stopping":
                raise TeleoperationStateError("Teleoperation is already stopping.")
            process = self._process
            teleop_alive = self._alive(process)
            previous_phase = self._phase
            self._phase = "stopping"
            self._cancel.set()
            self._stop_requested_at = time.monotonic()

        if teleop_alive and previous_phase == "ready":
            # Let the teleop script take the arms home and release arm_sdk itself.
            try:
                self._ipc_command("CMD_STOP")
            except TeleoperationError:
                with self._lock:
                    self._phase = previous_phase
                    self._cancel.clear()
                    self._stop_requested_at = None
                raise
        # Otherwise the session thread sees the cancel flag; its cleanup sends
        # SIGINT so the teleop finally-block still runs the arm go-home path.
        with self._lock:
            self._tracking = False
        return self.status()

    def shutdown(self) -> None:
        with self._lock:
            active = self._active()
        if not active:
            return
        try:
            self.stop()
        except TeleoperationError:
            self._cancel.set()
            with self._lock:
                process, camera = self._process, self._camera
            self._terminate(process, signal.SIGINT, 5.0)
            self._terminate(camera, signal.SIGINT, 3.0)
            self._detach_ros2_camera()

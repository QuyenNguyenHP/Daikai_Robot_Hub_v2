"""Manage the Quest 3 XR teleoperation session (R1_A5 + ST3215 gripper + D415).

Equivalent of ``xr_teleoperate/run_r1_quest.sh --walk`` launched from the web UI,
self-contained: every script, module and robot asset it runs is in this
repository (``reference_script/`` and ``xr_teleop/``). It runs
in locomotion (motion) mode: the robot stays in firmware FSM 811 and the arms
are blended in through ``arm_sdk``. Debug mode is never entered.

A session has three steps, run in a background thread so the HTTP request and
the motion-start lock are never held for the camera warm-up:

1. ``gripper.py status`` checks that the ST3215 servo answers.
2. ``python -m teleimager.image_server --rs`` serves the D415 head camera and gripper camera.
3. ``reference_script/teleop_hand_and_arm.py`` streams them to the Quest
   (immersive, side by side) and waits for CMD_START from the web UI.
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


InputMode = Literal["hand", "controller"]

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


class TeleoperationConfig:
    """Launcher settings. Defaults follow ``run_r1_quest.sh`` on the host PC."""

    def __init__(self, network_interface: Optional[str] = None) -> None:
        # Scripts, modules and robot assets all live in this repository.
        self.xr_root = os.path.join(PROJECT_ROOT, "xr_teleop")
        self.conda_setup = _env(
            "XR_TELEOP_CONDA_SETUP",
            os.path.expanduser("~/miniconda3/etc/profile.d/conda.sh"),
        )
        self.conda_env = _env("XR_TELEOP_CONDA_ENV", "xr_teleoperate")
        self.network_interface = _env(
            "XR_TELEOP_NETWORK_INTERFACE",
            network_interface or os.environ.get("UNITREE_NETWORK_INTERFACE", ""),
        )
        self.wifi_interface = _env("XR_TELEOP_WIFI_INTERFACE", "wlp3s0")
        # Fixed head pose for data collection: motor 29 (pitch), motor 30 (yaw), rad.
        self.head_pose = _env("XR_TELEOP_HEAD_POSE", "0.0135 0.1204").split()
        self.gripper_port = _env("XR_TELEOP_GRIPPER_PORT", "/dev/ttyACM0")
        self.gripper_side = _env("XR_TELEOP_GRIPPER_SIDE", "right")
        self.gripper_id = _env("XR_TELEOP_GRIPPER_ID", "6")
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

    def validate(self) -> None:
        checks = (
            (os.path.isfile(self.conda_setup), f"Conda setup script was not found: {self.conda_setup}"),
            (os.path.isdir(self.conda_env_dir), f"Conda environment was not found: {self.conda_env_dir}"),
            (os.path.isdir(self.teleop_dir), f"Project xr_teleop was not found: {self.teleop_dir}"),
            (os.path.isfile(os.path.join(self.teleimager_dir, "cam_config_server.yaml")),
             f"Camera config was not found in {self.teleimager_dir}"),
            (os.path.isfile(self.gripper_script), f"Gripper script was not found: {self.gripper_script}"),
            (os.path.isfile(self.script), f"Project teleoperation script was not found: {self.script}"),
            (bool(self.network_interface), "No robot network interface: start the backend with one, e.g. enp4s0."),
            (self.gripper_side in {"left", "right"}, "XR_TELEOP_GRIPPER_SIDE must be left or right."),
        )
        for ok, message in checks:
            if not ok:
                raise TeleoperationError(message)
        try:
            pitch, yaw = (float(value) for value in self.head_pose)
        except ValueError as exc:
            raise TeleoperationError("XR_TELEOP_HEAD_POSE must be two numbers: PITCH YAW (rad).") from exc
        if abs(pitch) > 0.6 or abs(yaw) > 0.6:
            raise TeleoperationError("XR_TELEOP_HEAD_POSE must stay within +-0.6 rad.")

    def shell(self, command: str) -> List[str]:
        return [
            "/bin/bash",
            "-c",
            f"source {shlex.quote(self.conda_setup)} && "
            f"conda activate {shlex.quote(self.conda_env)} && exec {command}",
        ]

    def gripper_status_command(self) -> List[str]:
        return self.shell(f"python {shlex.quote(self.gripper_script)} status")

    def camera_command(self) -> List[str]:
        # Run the project's teleimager copy, not the Conda env's installed one.
        return self.shell(
            f"env PYTHONPATH={shlex.quote(self.teleimager_src)} "
            "python -m teleimager.image_server --rs"
        )

    def teleop_command(self, xr_ip: str) -> List[str]:
        # R1_A5 + ST3215, controller input, immersive view, locomotion mode and
        # IPC control are fixed in the script itself.
        args = [
            "python", self.script,
            f"--gripper-side={self.gripper_side}",
            f"--gripper-port={self.gripper_port}",
            f"--gripper-id={self.gripper_id}",
            "--head-pose", *self.head_pose,
            f"--network-interface={self.network_interface}",
            f"--img-server-ip={xr_ip}",
        ]
        return self.shell(" ".join(shlex.quote(arg) for arg in args))


class RobotTeleoperationService:
    """Run one Quest teleoperation session and expose its status."""

    GRIPPER_TIMEOUT_S = 10.0
    CAMERA_TIMEOUT_S = 15.0
    CAMERA_READY_TEXT = "Running..."
    STOP_GRACE_S = 15.0  # arms go home and arm_sdk is released before exit
    IPC_TIMEOUT_S = 120.0  # controller init (head/waist pose, IK warm-up)
    IPC_DATA = "ipc://@xr_teleoperate_data.ipc"
    IPC_HEARTBEAT = "ipc://@xr_teleoperate_hb.ipc"

    def __init__(self, network_interface: Optional[str] = None) -> None:
        self._network_interface = network_interface
        self._lock = threading.Lock()
        self._output: _typing38.Deque[str] = deque(maxlen=120)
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
                "config": None if config is None else {
                    "arm": "R1_A5",
                    "end_effector": f"ST3215 ({config.gripper_side}, {config.gripper_port})",
                    "display_mode": "immersive",
                    "network_interface": config.network_interface,
                    "wifi_interface": config.wifi_interface,
                    "head_pose": " ".join(config.head_pose),
                },
            }

    def _log(self, line: str) -> None:
        with self._lock:
            self._output.append(line)

    # ----- IPC to the teleop process -----------------------------------
    def _ipc_command(self, command: str, timeout_seconds: float = 1.0) -> None:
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
            sock.send_json({"reqid": request_id, "cmd": command})
            if not sock.poll(round(timeout_seconds * 1000)):
                raise TeleoperationError(
                    "Teleoperation control is not ready yet. Try again shortly."
                )
            reply = sock.recv_json()
            if reply.get("status") != "ok" or reply.get("repid") != request_id:
                raise TeleoperationError(
                    f"Teleoperation rejected {command}: {reply.get('msg', 'unknown error')}"
                )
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
        for line in process.stdout:
            line = line.rstrip()
            if prefix == "camera" and self.CAMERA_READY_TEXT in line:
                self._camera_ready.set()
            self._log(f"[{prefix}] {line}")

    def _spawn(self, command: List[str], cwd: str, prefix: str) -> subprocess.Popen:
        process = subprocess.Popen(
            command,
            cwd=cwd,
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
    def start(self, input_mode: InputMode) -> Dict[str, object]:
        if input_mode != "controller":
            # R1 walk/manipulation (--motion) is driven by the Quest controllers:
            # sticks walk, X toggles WALK <-> MANIPULATION, A quits.
            raise TeleoperationError("Locomotion-mode teleoperation requires controller input.")

        config = TeleoperationConfig(self._network_interface)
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

    def _check_gripper(self, config: TeleoperationConfig) -> None:
        self._log(f"[hub] Checking ST3215 gripper on {config.gripper_port}...")
        try:
            result = subprocess.run(
                config.gripper_status_command(),
                cwd=config.xr_root,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                text=True,
                timeout=self.GRIPPER_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired as exc:
            raise TeleoperationError("Gripper status check timed out.") from exc
        for line in result.stdout.splitlines()[-8:]:
            self._log(f"[gripper] {line}")
        if result.returncode != 0:
            raise TeleoperationError(
                f"Gripper servo not responding on {config.gripper_port} (12 V power?)."
            )
        self._log("[hub] Gripper OK.")

    def _start_camera(self, config: TeleoperationConfig) -> None:
        self._log("[hub] Starting camera server (D415 + gripper camera)...")
        with self._lock:
            if self._cancel.is_set():
                return
            self._camera = self._spawn(config.camera_command(), config.teleimager_dir, "camera")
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
        raise TeleoperationError("Camera server did not report ready within 15 s.")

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
        with self._lock:
            if process is not None and process.poll() is not None:
                self._exit_code = process.returncode
            self._phase = "idle"
            self._tracking = False
        self._log("[hub] Session closed (camera server stopped).")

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

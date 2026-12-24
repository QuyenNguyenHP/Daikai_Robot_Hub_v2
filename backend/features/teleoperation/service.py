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

import os
import signal
import subprocess
import threading
import time
import typing as _typing38
import uuid
from collections import deque
from datetime import datetime, timezone
from typing import Dict, List, Optional

from backend.core.errors import TeleoperationError, TeleoperationStateError
from backend.features.teleoperation.xr_process import (
    XR_CAMERA_LABELS,
    InputMode,
    TeleoperationConfig,
    interface_ipv4,
)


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
        from backend.shared.camera.ros2_camera import Ros2CameraError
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
        from backend.shared.control.gripper import target_position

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

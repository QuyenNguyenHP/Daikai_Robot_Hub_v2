"""Bounded locomotion control for the Unitree R1."""

from __future__ import annotations

import json
import math
import os
import threading
import time
import typing as _typing38

from backend.infrastructure.dds.unitree_dds import UNITREE_DDS_INIT_LOCK

# ---------------------------------------------------------------------------
# USER SETTINGS
# Change these values to customize one-button movement on the Robot Control
# panel. Each press sends one bounded command using these settings.
# ---------------------------------------------------------------------------
COMMAND_DURATION = 1.0       # Seconds per Forward/Backward/Left/Right/Turn press.
LINEAR_SPEED = 0.5           # Forward/backward speed in metres per second.
LATERAL_SPEED = 0.4          # Left/right sidestep speed in metres per second.
TURN_SPEED_RAD_S = 1.0       # Left/right turn angular velocity magnitude.

# Internal alias used by the movement command table.
TURN_SPEED = TURN_SPEED_RAD_S

# Keep a full gait-sized command horizon while refreshing the target. The
# period is a minimum wait: synchronous RPC latency also contributes to it.
STREAM_VELOCITY_DURATION = 1.0
STREAM_UPDATE_PERIOD = 0.05

LOCOMOTION_FSM_ID = 811
LOCOMOTION_FSM_IDS = frozenset({811, 816})
FSM_NAMES = {
    0: "ZERO TORQUE",
    1: "DAMPING",
    4: "STANCE",
    701: "LIE TO STAND",
    702: "STAND TO LIE",
    811: "LOCOMOTION",
    816: "LOCOMOTION",
}

VELOCITY_COMMANDS = {
    "forward": (LINEAR_SPEED, 0.0, 0.0),
    "backward": (-LINEAR_SPEED, 0.0, 0.0),
    "left": (0.0, LATERAL_SPEED, 0.0),
    "right": (0.0, -LATERAL_SPEED, 0.0),
    "turn_left": (0.0, 0.0, TURN_SPEED),
    "turn_right": (0.0, 0.0, -TURN_SPEED),
}


class RobotControlError(RuntimeError):
    """Raised when the robot rejects or cannot execute a control command."""


class RobotControlBusyError(RobotControlError):
    """Raised when another control command is still running."""


class RobotControlStateError(RobotControlError):
    """Raised when a command is invalid for the current locomotion state."""


class RobotControlService:
    """Own one R1 LocoClient and execute short, serialized commands."""

    def __init__(self, network_interface: _typing38.Union[str, None] = None) -> None:
        self.network_interface = (
            network_interface or os.getenv("UNITREE_NETWORK_INTERFACE", "")
        ).strip()
        self._lock = threading.Lock()
        self._command_gate = threading.Lock()
        # Optional velocity filter for autonomous streams only (the lidar gate).
        # Manual Console/Teleoperation commands do not pass through it.
        self.autonomous_gate = None
        # Last velocity accepted by the robot in stream_velocity, after the gate
        # and the acceleration limit. Diagnostics only.
        self.last_stream_velocity = None
        self._mode_poll_lock = threading.Lock()
        self._mode_query_active = threading.Event()
        self._mode_confirmed_at = None
        self._state_lock = threading.Lock()
        self._client = None
        self._fsm_client = None
        self._mode_client = None
        self._fsm_generation = 0
        self._last_command_timing_ms = {}
        self._arm_list_client = None
        self._arm_list_lock = threading.Lock()
        self._arm_actions_read_at = None
        self._arm_client = None
        self._arm_actions = {}
        self._arm_action_ready_at = 0.0
        self._arm_action_wait_seconds = 5.0
        self._locomotion_started = False
        self._last_fsm_id: _typing38.Union[int, None] = None
        try:
            preferred_fsm_id = int(
                os.getenv("UNITREE_LOCOMOTION_FSM_ID", str(LOCOMOTION_FSM_ID))
            )
        except ValueError:
            preferred_fsm_id = LOCOMOTION_FSM_ID
        self._preferred_locomotion_fsm_id = (
            preferred_fsm_id
            if preferred_fsm_id in LOCOMOTION_FSM_IDS
            else LOCOMOTION_FSM_ID
        )
        self._last_action: _typing38.Union[str, None] = None
        self._last_code: _typing38.Union[int, None] = None
        self._error: _typing38.Union[str, None] = None
        self._accept_velocity_code_127 = os.getenv(
            "UNITREE_ACCEPT_VELOCITY_CODE_127", "true"
        ).strip().lower() not in {"0", "false", "no", "off"}
        self._manual_active = False
        self._manual_target = {}
        self._manual_hold = {}
        self._manual_speed_deg_s = None
        self._manual_deadline = 0.0
        self._polishing_stop = threading.Event()
        self._polishing_thread: _typing38.Union[threading.Thread, None] = None
        self._polishing_arm: _typing38.Union[str, None] = None
        self._polishing_speed_deg_s: _typing38.Union[float, None] = None
        self._polishing_hold_seconds: _typing38.Union[float, None] = None

    def status(self) -> _typing38.Dict[str, object]:
        with self._state_lock:
            payload = {
                "process_id": os.getpid(),
                "configured": bool(self.network_interface),
                "initialized": self._client is not None,
                "busy": self._command_gate.locked() or self._lock.locked(),
                "last_command_timing_ms": dict(self._last_command_timing_ms),
                "arm_actions": [{"id": key, "name": name} for key, name in sorted(self._arm_actions.items())],
                "arm_action_wait_seconds": self._arm_action_wait_seconds,
                "arm_action_cooldown_seconds": round(max(0.0, self._arm_action_ready_at - time.monotonic()), 1),
                "locomotion_started": self._locomotion_started,
                "last_fsm_id": self._last_fsm_id,
                "accepted_locomotion_fsm_ids": sorted(LOCOMOTION_FSM_IDS),
                "preferred_locomotion_fsm_id": self._preferred_locomotion_fsm_id,
                "last_action": self._last_action,
                "last_code": self._last_code,
                "error": self._error,
                "command_duration_seconds": COMMAND_DURATION,
                "linear_speed_mps": LINEAR_SPEED,
                "lateral_speed_mps": LATERAL_SPEED,
                "turn_speed_radps": TURN_SPEED,
                "accept_velocity_code_127": self._accept_velocity_code_127,
                "polishing_active": bool(
                    self._polishing_thread and self._polishing_thread.is_alive()
                ),
                "manual_arm_active": self._manual_active,
                "manual_arm_targets_rad": (
                    {**self._manual_hold, **self._manual_target} if self._manual_active else {}
                ),
                "polishing_arm": self._polishing_arm,
                "polishing_speed_deg_s": self._polishing_speed_deg_s,
                "polishing_hold_seconds": self._polishing_hold_seconds,
            }
        return payload

    def _client_instance(self):
        if self._client is not None:
            return self._client
        self._client = self._create_loco_client()
        return self._client

    def _create_loco_client(self):
        if not self.network_interface:
            raise RobotControlError("UNITREE_NETWORK_INTERFACE is not configured.")

        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.r1.loco.r1_loco_client import LocoClient
        except ImportError as exc:
            raise RobotControlError(
                f"Unitree SDK could not be imported: {exc}"
            ) from exc

        try:
            with UNITREE_DDS_INIT_LOCK:
                ChannelFactoryInitialize(0, self.network_interface)
                client = LocoClient()
                client.SetTimeout(3.0)
                client.Init()
        except Exception as exc:
            raise RobotControlError(
                f"Could not initialize the Unitree locomotion client: {exc}"
            ) from exc

        return client

    def _arm_client_instance(self):
        if self._arm_client is not None:
            return self._arm_client
        self._arm_client = self._create_arm_client()
        return self._arm_client

    def _create_arm_client(self, timeout=10.0):
        if not self.network_interface:
            raise RobotControlError("UNITREE_NETWORK_INTERFACE is not configured.")
        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient
            with UNITREE_DDS_INIT_LOCK:
                ChannelFactoryInitialize(0, self.network_interface)
                client = G1ArmActionClient()
                client.SetTimeout(timeout)
                client.Init()
            return client
        except Exception as exc:
            raise RobotControlError(f"Could not initialize the arm-action client: {exc}") from exc

    @staticmethod
    def _collect_arm_actions(value, actions) -> None:
        """Accept the nested action-list response used by the R1 firmware."""
        if isinstance(value, dict):
            if "id" in value and "name" in value:
                try:
                    actions[int(value["id"])] = str(value["name"])
                except (TypeError, ValueError):
                    pass
            for child in value.values():
                RobotControlService._collect_arm_actions(child, actions)
        elif isinstance(value, list):
            for child in value:
                RobotControlService._collect_arm_actions(child, actions)

    def _read_arm_actions(self, client):
        code, payload = client.GetActionList()
        self._require_success(code, "read arm actions")
        actions = {}
        self._collect_arm_actions(payload, actions)
        with self._state_lock:
            self._arm_actions = actions
            self._arm_actions_read_at = time.monotonic()
        return actions

    def available_arm_actions(self) -> _typing38.Dict[str, object]:
        # Discovery is read-only: never take the movement/command lock.
        with self._state_lock:
            recent = self._arm_actions_read_at is not None and time.monotonic() - self._arm_actions_read_at < 30.0
        if recent or not self._arm_list_lock.acquire(blocking=False):
            return self.status()
        try:
            if self._arm_list_client is None:
                self._arm_list_client = self._create_arm_client(timeout=3.0)
            self._read_arm_actions(self._arm_list_client)
        except RobotControlError:
            raise
        except Exception as exc:
            raise RobotControlError(f"Could not read arm actions: {exc}") from exc
        finally:
            self._arm_list_lock.release()
        return self.status()

    def _require_arm_ready(self) -> None:
        remaining = self._arm_action_ready_at - time.monotonic()
        if remaining > 0:
            raise RobotControlBusyError(f"Wait {remaining:.1f} seconds before sending another action.")

    def execute_arm_action(self, action_id: int) -> _typing38.Dict[str, object]:
        if not self._lock.acquire(blocking=False):
            raise RobotControlBusyError("Another robot control command is running.")
        action_name = f"arm_action_{action_id}"
        try:
            self._require_arm_ready()
            if self._polishing_thread and self._polishing_thread.is_alive():
                raise RobotControlBusyError("Stop crankshaft polishing before sending an arm action.")
            arm_client = self._arm_client_instance()
            actions = self._read_arm_actions(arm_client)
            if action_id not in actions:
                raise RobotControlStateError("This action is not advertised by the robot firmware. Refresh the action list.")
            action_name = actions[action_id]
            client = self._client_instance()
            fsm_id = self._fsm_id()
            self._set_fsm_state(fsm_id)
            if fsm_id != LOCOMOTION_FSM_ID:
                raise RobotControlStateError("Arm actions require locomotion FSM 811. Enable locomotion first.")
            # A timeout may occur after the robot received the command. Keep
            # the same cooldown even if the RPC result is uncertain.
            try:
                code = arm_client.ExecuteAction(action_id)
            finally:
                with self._state_lock:
                    self._arm_action_ready_at = time.monotonic() + self._arm_action_wait_seconds
            self._require_success(code, action_name)
            self._set_result(action_name, code=code)
        except RobotControlError as exc:
            self._set_result(action_name, error=str(exc))
            raise
        except Exception as exc:
            message = f"Arm action failed: {exc}"
            self._set_result(action_name, error=message)
            raise RobotControlError(message) from exc
        finally:
            self._lock.release()
        return {"ok": True, "action_id": action_id, "action_name": action_name, **self.status()}

    def _fsm_id(self) -> int:
        # Read responses use a separate SDK client from motion writes. Never
        # authorize motion from cached FSM state if this live query fails.
        if self._fsm_client is None:
            self._fsm_client = self._create_loco_client()
        return self._read_fsm_id(self._fsm_client)

    def _mode_fsm_id(self):
        if self._mode_client is None:
            self._mode_client = self._create_loco_client()
        return self._read_fsm_id(self._mode_client)

    @staticmethod
    def _read_fsm_id(client):
        try:
            from unitree_sdk2py.r1.loco.r1_loco_api import (
                ROBOT_API_ID_LOCO_GET_FSM_ID,
            )
        except ImportError as exc:
            raise RobotControlError(
                f"Unitree FSM API could not be imported: {exc}"
            ) from exc

        code, data = client._Call(ROBOT_API_ID_LOCO_GET_FSM_ID, "{}")
        if code != 0:
            raise RobotControlError(f"FSM mode query failed with code {code}.")
        try:
            return int(json.loads(data)["data"])
        except (TypeError, ValueError, KeyError, json.JSONDecodeError) as exc:
            raise RobotControlError(
                "The robot FSM mode response could not be decoded."
            ) from exc

    def _require_locomotion(self, client) -> None:
        # Query the robot instead of relying only on local state. The backend
        # may have started while the robot was already in locomotion mode.
        fsm_id = self._fsm_id()
        self._set_fsm_state(fsm_id)
        if fsm_id not in LOCOMOTION_FSM_IDS:
            raise RobotControlStateError(
                "Enable locomotion before sending robot control commands; "
                f"accepted FSM IDs are {sorted(LOCOMOTION_FSM_IDS)}, got {fsm_id}."
            )

    def _set_fsm_state(self, fsm_id: int) -> None:
        with self._state_lock:
            self._last_fsm_id = fsm_id
            self._fsm_generation += 1
            self._mode_confirmed_at = None
            self._locomotion_started = fsm_id in LOCOMOTION_FSM_IDS
            if self._locomotion_started:
                self._preferred_locomotion_fsm_id = fsm_id

    def _mode_payload(
        self,
        fsm_id: _typing38.Union[int, None],
        *,
        control_busy: bool,
        stale: bool,
    ) -> _typing38.Dict[str, object]:
        if fsm_id is None:
            fsm_name = "UNKNOWN"
            display = "Mode query pending"
        else:
            fsm_name = FSM_NAMES.get(fsm_id, "UNKNOWN/UNDOCUMENTED")
            display = f"{fsm_name} (ID {fsm_id})"
        return {
            "process_id": os.getpid(),
            "configured": bool(self.network_interface),
            "fsm_id": fsm_id,
            "fsm_name": fsm_name,
            "display": display,
            "control_busy": control_busy,
            "stale": stale,
        }

    @staticmethod
    def _require_success(code: int, action: str) -> None:
        if code == 3104:
            raise RobotControlError(
                f"Timed out waiting for {action.replace('_', ' ')} response (code 3104). "
                "The command outcome is unknown; check the robot state before retrying."
            )
        if code != 0:
            raise RobotControlError(
                f"Robot rejected {action.replace('_', ' ')} with code {code}."
            )

    def _require_velocity_success(self, code: int, action: str) -> None:
        # Some R1 ai_sport firmware executes SetVelocity but returns 127 for
        # every velocity request while in locomotion FSM 811/816.
        if code == 127 and self._accept_velocity_code_127:
            return
        self._require_success(code, action)

    def _set_result(
        self,
        action: str,
        code: _typing38.Union[int, None] = None,
        error: _typing38.Union[str, None] = None,
    ) -> None:
        with self._state_lock:
            self._last_action = action
            self._last_code = code
            self._error = error

    def _manual_arm_heartbeat(self):
        # Use the background FSM reader without taking the movement lock.
        with self._state_lock:
            session = self._polishing_thread
            active = self._manual_active and not self._polishing_stop.is_set()
        if active and self._mode_poll_lock.acquire(blocking=False):
            try:
                fsm_id = self._mode_fsm_id()
            finally:
                self._mode_poll_lock.release()
            with self._state_lock:
                if session is self._polishing_thread and self._manual_active:
                    if fsm_id not in LOCOMOTION_FSM_IDS:
                        self._polishing_stop.set()
                    elif not self._polishing_stop.is_set() and time.monotonic() < self._manual_deadline:
                        self._manual_deadline = time.monotonic() + 6.0
        return self.status()

    def manual_arm(self, action, values=None, speed_deg_s=None):
        if action == "heartbeat":
            return self._manual_arm_heartbeat()
        from backend.shared.control.manual_arm import (
            DEFAULT_SPEED,
            MAX_SPEED,
            MIN_SPEED,
            run_manual,
            validate_pose,
        )
        if not self._lock.acquire(blocking=False):
            raise RobotControlBusyError("Another robot command is running.")
        try:
            if action == "stop":
                if self._manual_active:
                    self._stop_polishing()
                return self.status()
            if speed_deg_s is not None and not MIN_SPEED <= speed_deg_s <= MAX_SPEED:
                raise RobotControlStateError(f"Arm speed must be between {MIN_SPEED:g} and {MAX_SPEED:g} °/s.")
            if action == "speed" and speed_deg_s is None:
                raise RobotControlStateError("Select an arm speed.")
            if action == "speed" and not self._manual_active:
                return self.status()
            try:
                pose = validate_pose(values or {}) if action == "apply" else {}
            except (ValueError, TypeError) as exc:
                raise RobotControlStateError(str(exc)) from exc
            self._require_arm_ready()
            if self._polishing_thread and self._polishing_thread.is_alive() and not self._manual_active:
                raise RobotControlBusyError("Stop polishing first.")
            self._client_instance()
            fsm_id = self._fsm_id()
            self._set_fsm_state(fsm_id)
            if fsm_id not in LOCOMOTION_FSM_IDS:
                if self._manual_active:
                    self._polishing_stop.set()
                raise RobotControlStateError(f"Manual arms require FSM 811 or 816. Current FSM is {fsm_id}.")
            with self._state_lock:
                start_session = not self._manual_active
                if action == "speed" and start_session:
                    raise RobotControlBusyError("Arm control has ended.")
                # Slider updates are patches. Never assign Home to joints the
                # operator has not selected; the worker retains their measured
                # startup positions and previously accepted targets.
                if self._manual_active:
                    if self._polishing_stop.is_set() or time.monotonic() >= self._manual_deadline:
                        raise RobotControlBusyError("Arm control is releasing. Wait for the session to end.")
                    self._manual_target.update(pose)
                else:
                    self._manual_hold = {}
                    self._manual_target = dict(pose)
                if speed_deg_s is not None:
                    self._manual_speed_deg_s = speed_deg_s
                elif not self._manual_active:
                    self._manual_speed_deg_s = DEFAULT_SPEED
                self._manual_deadline = time.monotonic() + 6.0
            if start_session:
                self._polishing_stop.clear()
                self._manual_active = True
                def worker():
                    try:
                        run_manual(self)
                    except Exception as exc:
                        self._set_result("manual_arm", error=str(exc))
                    finally:
                        with self._state_lock:
                            self._manual_active = False
                self._polishing_thread = threading.Thread(target=worker, name="manual-arm", daemon=True)
                self._polishing_thread.start()
            return self.status()
        finally:
            self._lock.release()

    def _polishing_worker(
        self, client, arm: str, speed_deg_s: float, hold_seconds: float
    ) -> None:
        try:
            from backend.shared.control.polishing import run_polishing_action

            code = run_polishing_action(
                client,
                arm=arm,
                speed_deg_s=speed_deg_s,
                hold_duration=hold_seconds,
                stop_event=self._polishing_stop,
            )
            if code != 0:
                self._set_result(
                    "crankshaft_polishing", error=f"Polishing stopped with code {code}."
                )
        except Exception as exc:
            self._set_result(
                "crankshaft_polishing", error=f"Crankshaft polishing failed: {exc}"
            )
        finally:
            with self._state_lock:
                self._polishing_arm = None
                self._polishing_speed_deg_s = None
                self._polishing_hold_seconds = None

    def _stop_polishing(self) -> None:
        thread = self._polishing_thread
        if thread is None or not thread.is_alive():
            self._polishing_thread = None
            return
        self._polishing_stop.set()
        thread.join(timeout=5.0)
        if thread.is_alive():
            raise RobotControlBusyError("Polishing is still releasing arm control.")
        self._polishing_thread = None

    def execute(
        self,
        action: str,
        *,
        arm: str = "right",
        speed_deg_s: float = 120.0,
        hold_seconds: float = 0.05,
    ) -> _typing38.Dict[str, object]:
        if not self._command_gate.acquire(blocking=False):
            raise RobotControlBusyError("Another robot control command is running.")
        if not self._lock.acquire(blocking=False):
            self._command_gate.release()
            raise RobotControlBusyError("Another robot control command is running.")

        command_started = time.monotonic()
        timing = {}
        details: _typing38.Dict[str, object] = {}
        try:
            if action not in {"stop", "disable", "stance", "zero_torque", "crankshaft_stop"}:
                self._require_arm_ready()
            client = self._client_instance()

            polishing_active = bool(
                self._polishing_thread and self._polishing_thread.is_alive()
            )
            if polishing_active and action != "crankshaft_stop":
                raise RobotControlBusyError(
                    "Stop crankshaft polishing before sending another command."
                )

            if action == "stance":
                with self._state_lock:
                    locomotion_started = self._locomotion_started
                if locomotion_started:
                    # Some R1 firmware returns 127 for this best-effort stop
                    # while still accepting the following FSM transition.
                    client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                code = client.SetFsmId(4)
                self._require_success(code, "enter stance mode")
                self._set_fsm_state(4)

            elif action == "zero_torque":
                code = client.SetFsmId(0)
                self._require_success(code, "enter zero torque mode")
                self._set_fsm_state(0)

            elif action == "enable":
                code = client.SetFsmId(4)
                self._require_success(code, "enter stance mode")
                time.sleep(0.5)
                with self._state_lock:
                    locomotion_fsm_id = self._preferred_locomotion_fsm_id
                code = client.SetFsmId(locomotion_fsm_id)
                self._require_success(code, "enable locomotion")
                self._set_fsm_state(locomotion_fsm_id)

            elif action == "teleoperation_stop":
                # XR arm control enters FSM 816. Restore the R1's normal
                # locomotion state immediately when the web UI stops teleop.
                client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                code = client.SetFsmId(LOCOMOTION_FSM_ID)
                self._require_success(code, "restore locomotion after teleoperation")
                self._set_fsm_state(LOCOMOTION_FSM_ID)

            elif action == "disable":
                code = client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                self._require_velocity_success(code, "disable control")
                code = client.SetFsmId(4)
                self._require_success(code, "return to stance mode")
                self._set_fsm_state(4)

            elif action == "stop":
                self._require_locomotion(client)
                code = client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                self._require_velocity_success(code, action)

            elif action == "lie_to_stand":
                fsm_id = self._fsm_id()
                self._set_fsm_state(fsm_id)
                if fsm_id not in {0, 1}:
                    raise RobotControlStateError(
                        "Lie to stand is only available in zero torque or damping "
                        f"mode (FSM 0 or 1); current FSM is {fsm_id}."
                    )
                client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                code = client.SetFsmId(4)
                self._require_success(code, "enter stance before lie to stand")
                self._set_fsm_state(4)
                time.sleep(3.0)
                code = client.SetFsmId(701)
                self._require_success(code, action)
                self._set_fsm_state(701)

            elif action == "stand_to_lie":
                self._require_locomotion(client)
                client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                code = client.SetFsmId(702)
                self._require_success(code, action)
                self._set_fsm_state(702)

            elif action == "crankshaft_start":
                self._require_locomotion(client)
                if self._last_fsm_id != LOCOMOTION_FSM_ID:
                    raise RobotControlStateError(
                        "Crankshaft polishing requires locomotion FSM 811."
                    )
                self._polishing_stop.clear()
                with self._state_lock:
                    self._polishing_arm = arm
                    self._polishing_speed_deg_s = speed_deg_s
                    self._polishing_hold_seconds = hold_seconds
                self._polishing_thread = threading.Thread(
                    target=self._polishing_worker,
                    args=(client, arm, speed_deg_s, hold_seconds),
                    name="robot-crankshaft-polishing",
                    daemon=True,
                )
                self._polishing_thread.start()
                details = {
                    "arm": arm,
                    "speed_deg_s": speed_deg_s,
                    "hold_seconds": hold_seconds,
                }

            elif action == "crankshaft_stop":
                self._stop_polishing()
                code = 0

            elif action in VELOCITY_COMMANDS:
                check_started = time.monotonic()
                try:
                    self._require_locomotion(client)
                finally:
                    timing['fsm_check'] = round((time.monotonic() - check_started) * 1000, 1)
                vx, vy, omega = VELOCITY_COMMANDS[action]
                send_started = time.monotonic()
                try:
                    code = client.SetVelocity(vx, vy, omega, COMMAND_DURATION)
                finally:
                    timing['velocity_rpc'] = round((time.monotonic() - send_started) * 1000, 1)
                self._require_velocity_success(code, action)

            else:
                raise RobotControlError(f"Unsupported robot action: {action}")

            self._set_result(action, code=code)
        except RobotControlError as exc:
            self._set_result(action, error=str(exc))
            raise
        except Exception as exc:
            message = f"Robot control failed: {exc}"
            self._set_result(action, error=message)
            raise RobotControlError(message) from exc
        finally:
            timing['total'] = round((time.monotonic() - command_started) * 1000, 1)
            with self._state_lock:
                self._last_command_timing_ms = timing
            self._lock.release()
            self._command_gate.release()
        return {"ok": True, "action": action, **details, **self.status()}

    def execute_velocity(
        self,
        vx: float,
        vy: float,
        omega: float,
        duration_seconds: float,
        *,
        stop_event: _typing38.Union[threading.Event, None] = None,
        smooth: bool = False,
    ) -> _typing38.Dict[str, object]:
        """Send a bounded custom velocity command, then stop it explicitly."""
        values = (vx, vy, omega, duration_seconds)
        if not all(math.isfinite(value) for value in values):
            raise RobotControlError("Velocity and duration values must be finite.")
        if duration_seconds <= 0 or duration_seconds > COMMAND_DURATION:
            raise RobotControlError(
                f"Custom movement duration must be greater than 0 and at most "
                f"{COMMAND_DURATION:.1f} seconds."
            )
        if abs(vx) > LINEAR_SPEED or abs(vy) > LATERAL_SPEED or abs(omega) > TURN_SPEED:
            raise RobotControlError("Custom velocity exceeds configured robot limits.")
        if not self._lock.acquire(blocking=False):
            raise RobotControlBusyError("Another robot control command is running.")

        try:
            if self._polishing_thread and self._polishing_thread.is_alive():
                raise RobotControlBusyError("Release arm control first.")
            self._require_arm_ready()
            client = self._client_instance()
            self._require_locomotion(client)
            if stop_event is not None and stop_event.is_set():
                return {"ok": True, "cancelled": True, **self.status()}
            if smooth:
                # A bounded trapezoidal profile eases into and out of each
                # autonomous segment. Cancellation skips the remaining ramp.
                interval = 0.05
                ramp = min(0.3, duration_seconds / 2.0)
                started = time.monotonic()
                while True:
                    elapsed = time.monotonic() - started
                    if elapsed >= duration_seconds or (stop_event is not None and stop_event.is_set()):
                        break
                    scale = min(1.0, (elapsed + interval / 2.0) / ramp,
                                (duration_seconds - elapsed) / ramp)
                    remaining = duration_seconds - elapsed
                    code = client.SetVelocity(vx * scale, vy * scale, omega * scale, remaining)
                    self._require_velocity_success(code, "custom velocity movement")
                    delay = min(interval, remaining)
                    if stop_event is None:
                        time.sleep(delay)
                    else:
                        stop_event.wait(delay)
            else:
                code = client.SetVelocity(vx, vy, omega, duration_seconds)
                self._require_velocity_success(code, "custom velocity movement")
                self._set_result("custom_velocity", code=code)
                if stop_event is None:
                    time.sleep(duration_seconds)
                else:
                    stop_event.wait(duration_seconds)
            code = client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
            self._require_velocity_success(code, "stop custom velocity movement")
            self._set_result("stop", code=code)
        except RobotControlError as exc:
            self._set_result("custom_velocity", error=str(exc))
            raise
        except Exception as exc:
            message = f"Custom robot movement failed: {exc}"
            self._set_result("custom_velocity", error=message)
            raise RobotControlError(message) from exc
        finally:
            self._lock.release()
        return {"ok": True, "action": "custom_velocity", **self.status()}

    def stream_velocity(self, target, *, stop_event: threading.Event, recheck_locomotion: bool = False, required_fsm_id: _typing38.Optional[int] = None) -> None:
        """Refresh bounded velocities without stopping between perception updates.

        target(elapsed_seconds) returns (vx, vy, omega), or None on completion.
        The caller must return zero for unavailable/stale perception.
        """
        if not self._lock.acquire(blocking=False):
            raise RobotControlBusyError("Another robot control command is running.")
        client = None
        self.last_stream_velocity = None
        previous = (0.0, 0.0, 0.0)
        last_tick = time.monotonic()
        def check_mode():
            self._require_locomotion(client)
            if required_fsm_id is not None and self._last_fsm_id != required_fsm_id:
                raise RobotControlStateError('Hand Control requires FSM %s.' % required_fsm_id)
        try:
            self._require_arm_ready()
            client = self._client_instance()
            if self._polishing_thread and self._polishing_thread.is_alive():
                raise RobotControlBusyError("Release arm control first.")
            check_mode()
            last_fsm_check = time.monotonic()
            # Start with one normal ramp increment rather than a near-zero
            # first command caused by measuring two adjacent clock reads.
            last_tick = time.monotonic() - STREAM_UPDATE_PERIOD
            while not stop_event.is_set():
                now = time.monotonic()
                if recheck_locomotion and now - last_fsm_check >= 1.0:
                    # The separate command FSM reader performs a live check;
                    # failure exits through final zero, without retrying motion.
                    check_mode()
                    last_fsm_check = time.monotonic()
                dt = min(max(now - last_tick, 0.0), STREAM_VELOCITY_DURATION)
                last_tick = now
                desired = target(dt)
                if desired is None or stop_event.is_set():
                    break
                if (len(desired) != 3 or not all(math.isfinite(v) for v in desired)
                        or any(abs(v) > limit for v, limit in zip(desired, (LINEAR_SPEED, LATERAL_SPEED, TURN_SPEED)))):
                    raise RobotControlError("Streaming velocity exceeds configured robot limits.")
                gate = self.autonomous_gate
                if gate is not None:
                    # The gate only reduces velocity; an exception stops the stream.
                    gated = tuple(float(v) for v in gate(tuple(desired)))
                    if len(gated) != 3 or any(abs(g) > abs(d) + 1e-9 or g * d < 0 for g, d in zip(gated, desired)):
                        raise RobotControlError("Lidar gate returned an invalid velocity.")
                    desired = gated
                velocity = []
                for old, new, acceleration in zip(previous, desired, (0.6, 0.6, 1.5)):
                    # Stops and speed reductions take effect immediately. Only
                    # acceleration is limited, so obstacle braking is not delayed.
                    if old * new < 0:
                        value = 0.0
                    elif abs(new) <= abs(old):
                        value = new
                    else:
                        delta = acceleration * max(dt, 0.001)
                        value = old + max(-delta, min(delta, new - old))
                    velocity.append(value)
                previous = tuple(velocity)
                code = client.SetVelocity(*previous, STREAM_VELOCITY_DURATION)
                self._require_velocity_success(code, "continuous autonomous movement")
                self.last_stream_velocity = previous
                self._set_result("autonomous_velocity", code=code)
                stop_event.wait(STREAM_UPDATE_PERIOD)
        except RobotControlError as exc:
            self._set_result("autonomous_velocity", error=str(exc))
            raise
        except Exception as exc:
            self._set_result("autonomous_velocity", error=str(exc))
            raise RobotControlError(f"Continuous robot movement failed: {exc}") from exc
        finally:
            try:
                if client is not None:
                    code = client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
                    self._require_velocity_success(code, "stop autonomous movement")
                    self._set_result("stop", code=code)
            finally:
                self._lock.release()

    def confirm_hand_control_mode(self):
        """Fresh read on the independent status client; never accept cached state."""
        if not self._mode_poll_lock.acquire(blocking=False):
            raise RobotControlBusyError('FSM read in progress; wait briefly and enable again.')
        try:
            fsm_id = self._mode_fsm_id()
            if fsm_id != 811:
                raise RobotControlStateError('Hand Control requires FSM 811; current FSM is %s.' % fsm_id)
        finally:
            self._mode_poll_lock.release()

    def mode(self) -> _typing38.Dict[str, object]:
        """Read background FSM on its own client without holding command locks."""
        def cached(force_stale=False):
            with self._state_lock:
                fsm_id = self._last_fsm_id
                confirmed_at = self._mode_confirmed_at
            busy = self._command_gate.locked() or self._lock.locked()
            fresh = confirmed_at is not None and time.monotonic() - confirmed_at < 2.0
            return self._mode_payload(fsm_id, control_busy=busy, stale=force_stale or busy or not fresh)

        snapshot = cached()
        if not snapshot['stale']:
            return snapshot
        if self._command_gate.locked() or self._lock.locked() or not self._mode_poll_lock.acquire(blocking=False):
            return cached()
        self._mode_query_active.set()
        with self._state_lock:
            generation = self._fsm_generation
        try:
            fsm_id = self._mode_fsm_id()
            # A result started before an operator command must not overwrite
            # that command's newer state or reauthorize handover from old data.
            with self._state_lock:
                unchanged = generation == self._fsm_generation
            if not unchanged or self._command_gate.locked() or self._lock.locked():
                return cached(force_stale=True)
            # Commit under the same lock as command state updates.
            with self._state_lock:
                if generation != self._fsm_generation:
                    commit = False
                else:
                    self._last_fsm_id = fsm_id
                    self._locomotion_started = fsm_id in LOCOMOTION_FSM_IDS
                    if self._locomotion_started:
                        self._preferred_locomotion_fsm_id = fsm_id
                    self._mode_confirmed_at = time.monotonic()
                    commit = True
            return self._mode_payload(fsm_id, control_busy=False, stale=False) if commit else cached(force_stale=True)
        except RobotControlError:
            raise
        except Exception as exc:
            raise RobotControlError(f"FSM mode query failed: {exc}") from exc
        finally:
            self._mode_query_active.clear()
            self._mode_poll_lock.release()

    def stop(self) -> None:
        """Send a final stop during shutdown when the client was initialized."""
        client = self._client
        if client is None:
            return
        self._polishing_stop.set()
        thread = self._polishing_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=5.0)
        with self._lock:
            try:
                client.SetVelocity(0.0, 0.0, 0.0, COMMAND_DURATION)
            except Exception:
                pass

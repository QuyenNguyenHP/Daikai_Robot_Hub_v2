"""In-process autonomous walking using the shared stereo depth pipeline."""
from __future__ import annotations

import math
import threading
import time
import typing as _typing38
from collections import deque
from typing import Any

from backend.shared.control.service import RobotControlService
from backend.shared.vision.stereo_detection import (
    RobotStereoDetectionService,
    RobotStereoError,
)


class RobotAutoWalkError(RuntimeError):
    pass


# Maximum age of depth accepted while moving.
DEPTH_TIMEOUT_SECONDS = 0.5


class RobotAutoWalkService:
    def __init__(self, detector: RobotStereoDetectionService, controller: RobotControlService) -> None:
        self.detector = detector
        self.controller = controller
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: _typing38.Union[threading.Thread, None] = None
        self._events: _typing38.Deque[_typing38.Dict[str, Any]] = deque(maxlen=30)
        self._event: _typing38.Union[_typing38.Dict[str, Any], None] = None
        self._error: _typing38.Union[str, None] = None
        self._settings = self.default_settings()

    @staticmethod
    def default_settings() -> _typing38.Dict[str, _typing38.Union[int, float, str]]:
        return {"mode": "avoid", "follow_distance_m": 0.6, "forward_steps": 2, "max_right_turns": 10, "clearance_m": 0.5, "forward_speed_m_s": 0.4, "turn_speed_rad_s": 1.0}

    def status(self) -> _typing38.Dict[str, Any]:
        with self._lock:
            running = self._thread is not None and self._thread.is_alive()
            return {
                "configured": bool(self.controller.network_interface), "running": running,
                "stop_requested": running and self._stop_event.is_set(),
                "state": "running" if running else ("error" if self._error else "stopped"),
                "settings": dict(self._settings), "event": dict(self._event) if self._event else None,
                "events": [dict(event) for event in self._events], "output": [],
                "error": self._error, "exit_code": None,
            }

    def _publish(self, event_type: str, message: str, **details: object) -> None:
        event = {"type": event_type, "message": message, **details}
        with self._lock:
            self._event = event
            self._events.append(dict(event))

    def start(self, forward_steps: int, max_right_turns: int, clearance_m: float, forward_speed_m_s: float, turn_speed_rad_s: float, mode: str = "avoid", follow_distance_m: float = 0.6) -> _typing38.Dict[str, Any]:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise RobotAutoWalkError("Autonomous walking is already running.")
            if not self.controller.network_interface:
                raise RobotAutoWalkError("UNITREE_NETWORK_INTERFACE is not configured.")
            self._settings = {
                "mode": mode, "follow_distance_m": follow_distance_m,
                "forward_steps": forward_steps, "max_right_turns": max_right_turns, "clearance_m": clearance_m,
                "forward_speed_m_s": forward_speed_m_s, "turn_speed_rad_s": turn_speed_rad_s,
            }
            self._events.clear()
            self._event = {"type": "starting", "message": "Starting shared depth for autonomous walk…"}
            self._events.append(dict(self._event))
            self._error = None
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._run, name="robot-auto-walk", daemon=True)
            self._thread.start()
        return self.status()

    def _run(self) -> None:
        from backend.shared.vision.marker import follow_velocity
        settings = dict(self._settings)
        following = settings.get("mode") == "follow_marker"
        consumer = "autonomous_marker" if following else "autonomous_walk"
        initial_sequence = int(self.detector.status().get("frame_sequence", 0))
        sequence = initial_sequence
        last_fresh = time.monotonic()
        forward_seconds = turn_seconds = 0.0
        previous_motion = "waiting"
        blocked = False
        last_event = None
        following_forward = False

        def publish(kind, message, **details):
            nonlocal last_event
            event = (kind, message, details)
            if event != last_event:
                self._publish(kind, message, **details)
                last_event = event

        def target(dt):
            nonlocal sequence, last_fresh, forward_seconds, turn_seconds, previous_motion, blocked
            nonlocal following_forward
            now = time.monotonic()
            if previous_motion == "forward":
                forward_seconds += dt
            elif previous_motion == "turn":
                turn_seconds += dt
            if not following and forward_seconds >= float(settings["forward_steps"]):
                return None
            status = self.detector.status()
            if status.get("state") == "error":
                raise RobotStereoError(str(status.get("error") or "Stereo depth error."))
            current = int(status.get("frame_sequence", 0))
            depth_sequence = status.get("depth_frame_sequence")
            if current > sequence and depth_sequence == current and status.get("connected"):
                sequence = current
                last_fresh = now
            age = status.get("last_frame_age_seconds")
            fresh = (sequence > initial_sequence and current == sequence
                     and depth_sequence == current and status.get("connected")
                     and isinstance(age, (float, int)) and math.isfinite(age)
                     and 0 <= age <= DEPTH_TIMEOUT_SECONDS
                     and now - last_fresh <= DEPTH_TIMEOUT_SECONDS)
            if not fresh:
                following_forward = False
                previous_motion = "waiting"
                publish("waiting", "Waiting stopped for fresh depth.")
                return (0.0, 0.0, 0.0)
            distance = status.get("obstacle_distance_m")
            valid = isinstance(distance, (int, float)) and math.isfinite(distance) and distance > 0
            if following:
                marker = status.get("marker")
                previous_motion = "waiting"
                if marker is None:
                    following_forward = False
                    publish("searching", "Marker ID 0 not visible or depth unreliable. Waiting stopped.")
                    return (0.0, 0.0, 0.0)
                vx, omega = follow_velocity(marker, distance if valid else None, settings,
                                            moving=following_forward)
                following_forward = vx > 0
                if vx:
                    message = "Approaching marker ID 0."
                elif not valid:
                    message = "Forward motion blocked: corridor depth unreliable."
                elif distance < float(settings["clearance_m"]):
                    message = "Forward motion blocked: obstacle in travel corridor."
                elif abs(marker["bearing_rad"]) > 0.25:
                    message = "Aligning with marker before moving forward."
                else:
                    message = "Holding follow distance."
                publish("following", message,
                        marker_distance_m=round(marker["distance_m"], 3),
                        bearing_rad=round(marker["bearing_rad"], 3),
                        target_distance_m=settings["follow_distance_m"],
                        clearance_m=round(distance, 3) if valid else None,
                        commanded_forward_m_s=round(vx, 3),
                        commanded_turn_rad_s=round(omega, 3))
                return (vx, 0.0, omega)
            if not valid:
                previous_motion = "waiting"
                publish("waiting", "Depth unreliable. Waiting stopped.")
                return (0.0, 0.0, 0.0)
            details = dict(completed_steps=min(int(forward_seconds), int(settings["forward_steps"])),
                           target_steps=settings["forward_steps"],
                           completed_turns=int(turn_seconds), distance_m=round(distance, 3))
            # Hysteresis prevents forward/turn oscillation near the threshold.
            threshold = float(settings["clearance_m"]) + (0.1 if previous_motion == "turn" else 0.0)
            if distance < threshold:
                if turn_seconds >= float(settings["max_right_turns"]):
                    blocked = True
                    publish("blocked", f"Cumulative turn limit ({settings['max_right_turns']} s) reached; clearance {distance:.2f} m is below {threshold:.2f} m. Robot stopped.", **details)
                    return None
                previous_motion = "turn"
                publish("turn", "Turning right while checking depth.", **details)
                return (0.0, 0.0, -float(settings["turn_speed_rad_s"]))
            previous_motion = "forward"
            publish("walking", "Walking continuously while checking depth.", **details)
            return (float(settings["forward_speed_m_s"]), 0.0, 0.0)

        try:
            self.detector.acquire_depth_consumer(consumer)
            self.controller.stream_velocity(target, stop_event=self._stop_event)
            if self._stop_event.is_set():
                self._publish("stopped", "Autonomous walk stopped.")
            elif not blocked:
                self._publish("complete", "Autonomous walk completed.")
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
            self._publish("error", f"Autonomous walk stopped: {exc}")
        finally:
            self.detector.release_depth_consumer(consumer)

    def stop(self) -> _typing38.Dict[str, Any]:
        self._stop_event.set()
        return self.status()

    def shutdown(self) -> None:
        self.stop()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=5.0)

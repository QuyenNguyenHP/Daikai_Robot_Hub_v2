"""Read-only R1 IMU telemetry from the low-state DDS topic."""
import math
import os
import time

from backend.shared.telemetry.battery import RobotBatteryService

IMU_READ_HZ = 20
ARM_JOINT_IDS = (*range(15, 20), *range(22, 27))
ARM_SAMPLE_MAX_AGE = 1.0


class RobotIMUService(RobotBatteryService):
    """Reuse the telemetry subscription lifecycle with the R1 LowState type."""

    def __init__(self, network_interface=None, topic=None):
        super().__init__(network_interface, topic or os.getenv("UNITREE_IMU_TOPIC", "rt/lowstate"))
        self._arm_sample = None
        self.on_heading = None      # called with the heading (rad) from the 20 Hz telemetry thread

    def _message_type(self):
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        return LowState_

    def _create_subscriber(self, message_type):
        from backend.infrastructure.dds.telemetry_subscriber import (
            LatestTelemetrySubscriber,
        )
        return LatestTelemetrySubscriber(self.topic, message_type, interval=1.0 / IMU_READ_HZ)

    def _handle_message(self, message):
        motors = getattr(message, "motor_state", ())
        if len(motors) > ARM_JOINT_IDS[-1]:
            angles = {str(index): float(motors[index].q) for index in ARM_JOINT_IDS}
            if all(math.isfinite(angle) for angle in angles.values()):
                with self._lock:
                    self._arm_sample = (time.monotonic(), angles)
        imu = message.imu_state
        reading = {
            "rpy_deg": [math.degrees(float(v)) for v in imu.rpy],
            "gyroscope_rad_s": [float(v) for v in imu.gyroscope],
            "accelerometer_m_s2": [float(v) for v in imu.accelerometer],
            "quaternion_wxyz": [float(v) for v in imu.quaternion],
            "temperature_c": int(imu.temperature),
            "updated_at": time.time(),
        }
        if not all(math.isfinite(v) for key, values in reading.items()
                   for v in (values if isinstance(values, list) else [values])):
            return
        with self._lock:
            self._reading = reading
            self._last_update_at = reading["updated_at"]
            self._message_count += 1
            self._state = "connected"
            self._error = None
        if self.on_heading is not None:
            self.on_heading(float(imu.rpy[2]))

    def status(self):
        result = super().status()
        result["imu"] = result.pop("battery")
        with self._lock:
            sample = self._arm_sample
            result["arm_joints_rad"] = (
                dict(sample[1]) if sample and not self._stop_event.is_set()
                and time.monotonic() - sample[0] < ARM_SAMPLE_MAX_AGE else None
            )
        return result

"""Manual upper-body targets; the publisher retains its 100 Hz control rate."""
import math
import time

from backend.shared.control.polishing import (
    CONTROL_PERIOD,
    STATE_TIMEOUT,
    PolishingController,
    _action_poses,
)

HOME = _action_poses("both")[0]
# unitreerobotics/unitree_ros, robots/r1_description/R1.urdf (radians).
MODEL_LIMITS = {
    15: (-3.1416, 2.0944), 16: (-0.22689, 2.4784),
    17: (-1.9199, 1.9199), 18: (-0.97564, 2.1852), 19: (-1.9199, 1.9199),
    22: (-3.1416, 2.0944), 23: (-2.47849, 0.2268),
    24: (-1.9199, 1.9199), 25: (-0.97564, 2.1852), 26: (-1.9199, 1.9199),
}
# Keep a degree of margin from the model's joint endpoints.
MARGIN = math.radians(1)
JOINT_LIMITS = {
    index: (lower + MARGIN, upper - MARGIN)
    for index, (lower, upper) in MODEL_LIMITS.items()
}
MIN_SPEED = 30.0
DEFAULT_SPEED = 40.0
MAX_SPEED = 60.0


def validate_pose(values):
    if not values or not set(values).issubset({str(i) for i in HOME}):
        raise ValueError("Supply one or more valid arm joint targets.")
    pose = {int(i): float(q) for i, q in values.items()}
    for index, q in pose.items():
        lower, upper = JOINT_LIMITS[index]
        if not lower <= q <= upper:
            raise ValueError(f"Joint {index} target must be within {math.degrees(lower):.2f}° to {math.degrees(upper):.2f}°.")
    return pose


def run_manual(service):
    controller = PolishingController(math.radians(DEFAULT_SPEED), "both")
    controller.stop_event = service._polishing_stop
    initialized = False
    try:
        controller.initialize()
        initialized = True
        with service._state_lock:
            if time.monotonic() >= service._manual_deadline:
                return
        with controller.lock:
            initial_hold = {index: controller.commanded[index] for index in HOME}
        with service._state_lock:
            service._manual_hold = initial_hold
        if not controller.ramp_weight(1):
            return
        last_tick = time.monotonic()
        while not controller.stop_event.is_set():
            with service._state_lock:
                pose = dict(service._manual_target)
                speed = service._manual_speed_deg_s
                expired = time.monotonic() > service._manual_deadline
            if expired:
                break
            now = time.monotonic()
            # Read the newest target each tick; never finish an obsolete pose first.
            dt = max(0.0, min(now - last_tick, 2 * CONTROL_PERIOD))
            last_tick = now
            with controller.lock:
                if now - controller.last_state_time > STATE_TIMEOUT:
                    raise RuntimeError("rt/lowstate timed out")
                controller.commanded = follow_target(controller.commanded, pose, dt, speed)
            controller._write()
            controller.stop_event.wait(CONTROL_PERIOD)
    finally:
        if initialized:
            controller.close()
        else:
            controller.subscriber.Close()
            controller.publisher.Close()


def follow_target(current, target, dt, speed_deg_s=DEFAULT_SPEED):
    """Bound every joint step to the selected speed without target overshoot."""
    step = math.radians(speed_deg_s) * max(0.0, dt)
    result = dict(current)
    for index, goal in target.items():
        result[index] += max(-step, min(step, goal - current[index]))
    return result

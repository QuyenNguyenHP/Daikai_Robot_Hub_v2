"""Custom single gripper driven by a Feetech ST3215 servo over a serial bus adapter.

Reuses the STS protocol class and calibration constants from the repo-root gripper.py.
The XR input value follows televuer's convention: 10.0 = released/open, 0.0 = fully pressed/closed.
"""
import threading
import time

import numpy as np
import logging_mp

from gripper import STS, OPEN_POS, CLOSE_POS, SPEED, ACC, LOAD_LIMIT, R_TORQUE, R_ACC, status

logger_mp = logging_mp.getLogger(__name__)


class ST3215_Gripper_Controller:
    def __init__(self, left_gripper_value_in, right_gripper_value_in, dual_gripper_data_lock=None,
                 dual_gripper_state_out=None, dual_gripper_action_out=None,
                 side="right", port="/dev/ttyACM0", baud=1_000_000, servo_id=6,
                 input_range=(0.0, 10.0), fps=30.0, simulation_mode=False, xr_motion_data_ready_in=None):
        """
        side: which XR hand/controller drives the gripper ("left" or "right").
        input_range: XR value mapped to [closed, open]. Controller trigger: (0, 10). Hand pinch: about (2, 8).
        State/action outputs are normalized 0.0 (closed) .. 1.0 (open), written into the slot of `side`.
        """
        logger_mp.info("Initialize ST3215_Gripper_Controller...")
        self.side_idx = 0 if side == "left" else 1
        self.value_in = left_gripper_value_in if side == "left" else right_gripper_value_in
        self.lock = dual_gripper_data_lock
        self.state_out = dual_gripper_state_out
        self.action_out = dual_gripper_action_out
        self.servo_id = servo_id
        self.input_range = input_range
        self.fps = fps
        self.simulation_mode = simulation_mode
        self.xr_ready_in = xr_motion_data_ready_in
        self.running = True

        self.bus = None if simulation_mode else STS(port, baud)
        if self.bus is not None:
            st = status(self.bus, servo_id)          # raises IOError if the servo does not answer
            logger_mp.info(f"[ST3215] servo {servo_id} at position {st['position']}, {st['voltage_V']}V, {st['temp_C']}C")
            self.bus.write(servo_id, R_TORQUE, [1])

        self.thread = threading.Thread(target=self._control_thread, daemon=True)
        self.thread.start()
        logger_mp.info("Initialize ST3215_Gripper_Controller OK!")

    @staticmethod
    def _norm(pos):
        return float(np.clip((pos - CLOSE_POS) / (OPEN_POS - CLOSE_POS), 0.0, 1.0))

    def _send_goal(self, pos):
        pos = int(np.clip(pos, min(OPEN_POS, CLOSE_POS), max(OPEN_POS, CLOSE_POS)))
        self.bus.write(self.servo_id, R_ACC, [ACC, pos & 0xFF, pos >> 8, 0, 0, SPEED & 0xFF, SPEED >> 8])

    def _control_thread(self):
        last_goal = None
        holding_at = None      # set when an object was gripped: hold until the user opens again
        current_pos = OPEN_POS
        while self.running:
            t0 = time.time()
            try:
                ready = True
                if self.xr_ready_in is not None:
                    with self.xr_ready_in.get_lock():
                        ready = self.xr_ready_in.value
                with self.value_in.get_lock():
                    value = self.value_in.value

                if self.bus is not None:
                    st = status(self.bus, self.servo_id)
                    current_pos = st["position"]
                    load = abs(st["load_%"]) * 10
                else:
                    load = 0.0

                goal = np.interp(value, self.input_range, [CLOSE_POS, OPEN_POS]) if ready else current_pos

                if self.bus is not None:
                    closing = (goal - current_pos) * np.sign(OPEN_POS - CLOSE_POS) < 0
                    if holding_at is not None:
                        # release the hold only when the user commands a more open position than the grip point
                        if not closing and abs(goal - holding_at) > 30:
                            holding_at = None
                        else:
                            goal = holding_at
                    elif closing and load > LOAD_LIMIT:
                        holding_at = current_pos
                        goal = current_pos
                        logger_mp.info(f"[ST3215] object gripped (load {load / 10:.1f}%), holding at {current_pos}")

                    if last_goal is None or abs(goal - last_goal) > 10:
                        self._send_goal(goal)
                        last_goal = goal
                        if time.time() - getattr(self, "_last_log", 0) > 0.5:
                            self._last_log = time.time()
                            logger_mp.info(f"[ST3215] trigger {value:4.1f} -> goal {int(goal)} "
                                           f"({self._norm(goal) * 100:3.0f}% open), now at {current_pos}, load {load / 10:.1f}%")
                else:
                    current_pos = goal

                if self.lock is not None and self.state_out is not None and self.action_out is not None:
                    with self.lock:
                        self.state_out[self.side_idx] = self._norm(current_pos)
                        self.action_out[self.side_idx] = self._norm(goal)
            except Exception as e:
                logger_mp.warning(f"[ST3215] {e}")
            time.sleep(max(0.0, 1.0 / self.fps - (time.time() - t0)))

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)

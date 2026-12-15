"""Feetech ST3215 grippers (left and/or right) on one serial bus adapter.

Reuses the STS protocol class and the per-servo CALIBRATION from reference_script/gripper.py.
The XR input value follows televuer's convention: 10.0 = trigger released, 0.0 = fully pressed.
With trigger_opens (the default) a released trigger closes the gripper and pulling it
opens the gripper in proportion; trigger_opens=False restores released = open.

One thread owns the serial port and drives every gripper, so Quest triggers and
Robot Hub web commands never write the bus at the same time. A web command
(see handle_ipc) holds its gripper at the requested position until that side's
trigger moves by more than TAKEOVER_DELTA; then the Quest controls it again.
"""
import math
import threading
import time

import numpy as np
import logging_mp

from gripper import STS, CALIBRATION, SPEED, ACC, LOAD_LIMIT, R_ACC, hold, status

logger_mp = logging_mp.getLogger(__name__)

TAKEOVER_DELTA = 1.0   # trigger travel (of 0..10, i.e. 10%) that hands a web-commanded gripper back to the Quest
HOLD_RELEASE = 30      # steps more open than the grip point needed to leave a load-limit hold
GOAL_DEADBAND = 10     # steps; smaller goal changes are not resent
LOG_INTERVAL_S = 5.0   # per gripper; trigger logs would otherwise push camera errors out of the Robot Hub log


class _Gripper:
    def __init__(self, side, servo_id, value_in):
        if servo_id not in CALIBRATION:
            raise ValueError(f"Servo {servo_id}: no OPEN/CLOSE calibration in gripper.py")
        self.side, self.servo_id, self.value_in = side, servo_id, value_in
        self.open_pos, self.close_pos = CALIBRATION[servo_id]
        self.low, self.high = min(self.open_pos, self.close_pos), max(self.open_pos, self.close_pos)
        self.current_pos = self.open_pos
        self.goal = None
        self.last_goal = None
        self.holding_at = None   # set when an object was gripped: hold until a more open command
        self.state = {}
        self.web_goal = None     # position requested from Robot Hub, None = Quest trigger controls
        self.web_ref = None      # trigger value when the web command arrived
        self.last_log = 0.0
        self.last_error_log = 0.0

    def norm(self, pos):
        return float(np.clip((pos - self.close_pos) / (self.open_pos - self.close_pos), 0.0, 1.0))


class ST3215_Gripper_Controller:
    def __init__(self, left_gripper_value_in, right_gripper_value_in, dual_gripper_data_lock=None,
                 dual_gripper_state_out=None, dual_gripper_action_out=None,
                 grippers=None, port="/dev/ttyACM0", baud=1_000_000,
                 input_range=(0.0, 10.0), fps=30.0, simulation_mode=False, xr_motion_data_ready_in=None,
                 trigger_opens=True):
        """
        grippers: {"left": servo_id, "right": servo_id}; each side follows that XR controller's trigger.
            A gripper that does not answer at start-up is left out with a warning; at least one must answer.
        input_range: XR value range (pressed, released). Controller trigger: (0, 10).
        trigger_opens: True = released trigger closes the gripper, pulling it opens;
            False = released trigger opens the gripper, pulling it closes.
        State/action outputs are normalized 0.0 (closed) .. 1.0 (open): index 0 left, 1 right.
        """
        logger_mp.info("Initialize ST3215_Gripper_Controller...")
        grippers = {"right": 6} if grippers is None else grippers
        values = {"left": left_gripper_value_in, "right": right_gripper_value_in}
        self.lock = dual_gripper_data_lock
        self.state_out = dual_gripper_state_out
        self.action_out = dual_gripper_action_out
        self.input_range = input_range
        self.trigger_opens = trigger_opens
        self.fps = fps
        self.simulation_mode = simulation_mode
        self.xr_ready_in = xr_motion_data_ready_in
        self.web_lock = threading.Lock()
        self.running = True

        self.bus = None if simulation_mode else STS(port, baud)
        self.grippers = {}
        for side, servo_id in grippers.items():
            if side not in values:
                raise ValueError(f"Gripper side must be left or right, not {side!r}")
            gripper = _Gripper(side, int(servo_id), values[side])
            if self.bus is not None:
                try:
                    st = status(self.bus, gripper.servo_id)
                    # A goal write at the measured position enables torque without
                    # reactivating an old goal stored in the servo.
                    hold(self.bus, gripper.servo_id, st["position"])
                except OSError as e:
                    logger_mp.warning(f"[ST3215] {side} gripper (ID {gripper.servo_id}) not responding: {e}; "
                                      "continuing without it.")
                    continue
                gripper.current_pos = st["position"]
                gripper.state = st
                logger_mp.info(f"[ST3215] {side} gripper ID {gripper.servo_id} at position {st['position']}, "
                               f"{st['voltage_V']}V, {st['temp_C']}C")
            self.grippers[side] = gripper
        if not self.grippers:
            if self.bus is not None:
                self.bus.ser.close()
            raise IOError("No ST3215 gripper answered on the servo bus")

        self.thread = threading.Thread(target=self._control_thread, daemon=True)
        self.thread.start()
        logger_mp.info(f"Initialize ST3215_Gripper_Controller OK! Grippers: "
                       f"{', '.join(f'{s} ID {g.servo_id}' for s, g in self.grippers.items())}")

    # ----- Robot Hub web commands (called from the IPC thread) -------------
    def handle_ipc(self, msg):
        side = msg.get("side")
        gripper = self.grippers.get(side)
        if gripper is None:
            raise ValueError(f"The {side} gripper is not available in this teleoperation session")
        action = msg.get("action", "status")
        if action == "move":
            position = msg.get("position")
            if (not isinstance(position, (int, float)) or isinstance(position, bool)
                    or not math.isfinite(position) or not gripper.low <= position <= gripper.high):
                raise ValueError(f"Position must be within {gripper.low}..{gripper.high} for the {side} gripper")
            with self.web_lock:
                with gripper.value_in.get_lock():
                    gripper.web_ref = gripper.value_in.value
                gripper.web_goal = int(round(position))
            logger_mp.info(f"[ST3215] web command: {side} gripper -> {gripper.web_goal}")
        elif action != "status":
            raise ValueError(f"Unknown gripper action {action!r}")
        return self.snapshot(side)

    def snapshot(self, side):
        gripper = self.grippers[side]
        st = dict(gripper.state)
        with self.web_lock:
            web = gripper.web_goal is not None
        return {
            "side": side,
            "servo_id": gripper.servo_id,
            "position": int(gripper.current_pos),
            "target_position": None if gripper.goal is None else int(gripper.goal),
            "opening_percent": round(gripper.norm(gripper.current_pos) * 100, 1),
            "load_%": st.get("load_%"),
            "temp_C": st.get("temp_C"),
            "voltage_V": st.get("voltage_V"),
            "error": st.get("error", 0),
            "moving": bool(st.get("moving", False)),
            "control": "web" if web else "quest",
            "holding_object": gripper.holding_at is not None,
        }

    # ----- control loop ---------------------------------------------------
    def _send_goal(self, gripper, pos):
        pos = int(np.clip(pos, gripper.low, gripper.high))
        self.bus.write(gripper.servo_id, R_ACC, [ACC, pos & 0xFF, pos >> 8, 0, 0, SPEED & 0xFF, SPEED >> 8])

    def _step(self, gripper, ready):
        with gripper.value_in.get_lock():
            value = gripper.value_in.value

        if self.bus is not None:
            st = status(self.bus, gripper.servo_id)
            gripper.state = st
            gripper.current_pos = st["position"]
            load = abs(st["load_%"]) * 10
        else:
            load = 0.0

        with self.web_lock:
            if gripper.web_goal is not None and ready and abs(value - gripper.web_ref) > TAKEOVER_DELTA:
                gripper.web_goal = None
                logger_mp.info(f"[ST3215] {gripper.side} trigger moved: Quest controls the {gripper.side} gripper again")
            web_goal = gripper.web_goal

        if web_goal is not None:
            goal = web_goal
        elif ready:
            # value: input_range[0] = trigger fully pressed, input_range[1] = released
            targets = ([gripper.open_pos, gripper.close_pos] if self.trigger_opens
                       else [gripper.close_pos, gripper.open_pos])
            goal = np.interp(value, self.input_range, targets)
        else:
            goal = gripper.current_pos

        if self.bus is not None:
            closing = (goal - gripper.current_pos) * np.sign(gripper.open_pos - gripper.close_pos) < 0
            if gripper.holding_at is not None:
                # release the hold only when a more open position than the grip point is commanded
                if not closing and abs(goal - gripper.holding_at) > HOLD_RELEASE:
                    gripper.holding_at = None
                else:
                    goal = gripper.holding_at
            elif closing and load > LOAD_LIMIT:
                gripper.holding_at = gripper.current_pos
                goal = gripper.current_pos
                logger_mp.info(f"[ST3215] {gripper.side}: object gripped (load {load / 10:.1f}%), "
                               f"holding at {gripper.current_pos}")

            if gripper.last_goal is None or abs(goal - gripper.last_goal) > GOAL_DEADBAND:
                self._send_goal(gripper, goal)
                gripper.last_goal = goal
                if time.time() - gripper.last_log > LOG_INTERVAL_S:
                    gripper.last_log = time.time()
                    source = "web" if web_goal is not None else f"trigger {value:4.1f}"
                    logger_mp.info(f"[ST3215] {gripper.side}: {source} -> goal {int(goal)} "
                                   f"({gripper.norm(goal) * 100:3.0f}% open), now at {gripper.current_pos}, "
                                   f"load {load / 10:.1f}%")
        else:
            gripper.current_pos = goal
        gripper.goal = goal

    def _control_thread(self):
        while self.running:
            t0 = time.time()
            ready = True
            if self.xr_ready_in is not None:
                with self.xr_ready_in.get_lock():
                    ready = self.xr_ready_in.value
            for gripper in self.grippers.values():
                try:
                    self._step(gripper, ready)
                except Exception as e:
                    if time.time() - gripper.last_error_log > 1.0:
                        gripper.last_error_log = time.time()
                        logger_mp.warning(f"[ST3215] {gripper.side} gripper: {e}")
            if self.lock is not None and self.state_out is not None and self.action_out is not None:
                with self.lock:
                    for gripper in self.grippers.values():
                        index = 0 if gripper.side == "left" else 1
                        self.state_out[index] = gripper.norm(gripper.current_pos)
                        if gripper.goal is not None:
                            self.action_out[index] = gripper.norm(gripper.goal)
            time.sleep(max(0.0, 1.0 / self.fps - (time.time() - t0)))

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)

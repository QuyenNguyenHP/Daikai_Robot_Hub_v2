"""R1_A5 arm controller (rt/arm_sdk in locomotion mode, rt/lowcmd in debug mode)."""
import numpy as np
import threading
import time
from enum import IntEnum

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber # dds
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import ( LowCmd_  as hg_LowCmd, LowState_ as hg_LowState) # idl for R1
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.utils.crc import CRC


import logging_mp
logger_mp = logging_mp.getLogger(__name__)

from teleop.robot_control.dds_utils import wait_for_dds
from teleop.utils.head_tracking import HEAD_LIMITS, HEAD_POSE_MAX_AGE, validate_head_pose

kTopicLowCommand_Debug  = "rt/lowcmd"
kTopicLowCommand_Motion = "rt/arm_sdk"
kTopicLowState = "rt/lowstate"
HEAD_TARGET_LIMIT = np.array(HEAD_LIMITS)
HEAD_TRACKING_SPEED = 1.0  # rad/s per axis
MANIPULATION_FEEDBACK_MAX_AGE = 0.25

R1_A5_Num_Motors = 35
 

class MotorState:
    def __init__(self):
        self.q = None
        self.dq = None

class R1_A5_LowState:
    def __init__(self):
        self.motor_state = [MotorState() for _ in range(R1_A5_Num_Motors)]
        self.received_at = time.monotonic()

class DataBuffer:
    def __init__(self):
        self.data = None
        self.lock = threading.Lock()

    def GetData(self):
        with self.lock:
            return self.data

    def SetData(self, data):
        with self.lock:
            self.data = data

class R1_A5_ArmController:
    def __init__(self, motion_mode=False, simulation_mode=False, head_target_q=None, head_tracking=False):
        """head_target_q: neutral pitch (motor 29) and yaw (motor 30) in rad. None = zero."""
        logger_mp.info("Initialize R1_A5_ArmController...")
        self.head_target_q = np.zeros(2) if head_target_q is None else np.asarray(head_target_q, dtype=float)
        if self.head_target_q.shape != (2,):
            raise ValueError("head_target_q requires pitch and yaw in radians.")
        validate_head_pose(*self.head_target_q)
        self.head_tracking = head_tracking
        self._head_tracking_origin = self.head_target_q
        self._tracked_head_q = self.head_target_q
        self._tracked_head_expires_at = 0.0
        self.q_target = np.zeros(10)
        self.tauff_target = np.zeros(10)
        self.motion_mode = motion_mode
        self.simulation_mode = simulation_mode
        self.kp_high = 200.0
        self.kd_high = 3.0
        self.kp_low = 50.0
        self.kd_low = 2.0
        self.kp_medium = 40.0
        self.kd_medium = 2.0
        self.kp_wrist = 30.0
        self.kd_wrist = 2.0
        self.kp_head = 15.0
        self.kd_head = 1.0

        self.all_motor_q = None
        self.set_arm_velocity_limit()
        self.control_dt = 1.0 / 250.0

        if self.motion_mode:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Motion, hg_LowCmd)
        else:
            self.lowcmd_publisher = ChannelPublisher(kTopicLowCommand_Debug, hg_LowCmd)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber(kTopicLowState, hg_LowState)
        self.lowstate_subscriber.Init()
        self.lowstate_buffer = DataBuffer()
        self.mode_machine = None
        self.lowstate_sub_ready = False

        # initialize subscribe thread
        self.subscribe_thread = threading.Thread(target=self._subscribe_motor_state)
        self.subscribe_thread.daemon = True
        self.subscribe_thread.start()

        wait_for_dds(lambda: self.lowstate_sub_ready, "R1_A5_ArmController")

        # initialize hg's lowcmd msg
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        # R1/R1-A5 arm_sdk uses mode_pr as a percentage weight.  This differs from
        # G1/H1_2, which use an otherwise notused joint command as the weight.
        # In motion mode the arms start with Unitree's locomotion controller (weight 0); the program takes them over
        # only after enter_manipulation(). Debug mode owns every joint from the start.
        self.msg.mode_pr = 0
        self.arm_sdk_weight = 0.0 if self.motion_mode else 1.0
        self.arm_sdk_weight_target = self.arm_sdk_weight
        self.arm_sdk_ramp_rate = 1.0 / 1.5          # weight units per second
        self._head_active = not self.motion_mode    # head held at head_target_q
        self._head_cmd = None
        self._approach_until = 0.0                  # slow arm tracking right after taking over the arms
        self._approach_vel = 0.8                    # rad/s during that period
        self.msg.mode_machine = self.get_mode_machine()

        self.all_motor_q = self.get_current_motor_q()
        # hold the arms where they are (instead of zero) until the operator starts teleoperation
        self.q_target = self.get_current_dual_arm_q()
        logger_mp.debug(f"Current all body motor state q:\n{self.all_motor_q} \n")
        logger_mp.debug(f"Current two arms motor state q:\n{self.get_current_dual_arm_q()}\n")
        logger_mp.info("Initialize R1 A5 joint commands...")
        arm_indices = set(member.value for member in R1_A5_JointArmIndex)
        head_indices = set(member.value for member in R1_A5_JointHeadIndex)
        # Slot 12 is unused on R1-A5 and is waist roll on R1; slot 13 is waist
        # yaw on both. Neither waist joint is updated by teleoperation.
        waist_indices = {
            R1_A5_JointIndex.kWaistRollNotUsed.value,
            R1_A5_JointIndex.kWaistYaw.value,
        }
        arm_sdk_indices = arm_indices | head_indices | waist_indices
        for id in R1_A5_JointIndex:
            # rt/lowcmd still needs a complete low-level command.
            if self.motion_mode and id.value not in arm_sdk_indices:
                continue
            self.msg.motor_cmd[id].mode = 1
            if id.value in arm_indices:
                if self._Is_wrist_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_wrist
                    self.msg.motor_cmd[id].kd = self.kd_wrist
                elif self._Is_medium_arm_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_medium
                    self.msg.motor_cmd[id].kd = self.kd_medium
                else:
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
            elif id.value in head_indices:
                self.msg.motor_cmd[id].kp = self.kp_head
                self.msg.motor_cmd[id].kd = self.kd_head
            elif id.value in waist_indices:
                self.msg.motor_cmd[id].kp = self.kp_low
                self.msg.motor_cmd[id].kd = self.kd_high
            else:
                if self._Is_weak_motor(id):
                    self.msg.motor_cmd[id].kp = self.kp_low
                    self.msg.motor_cmd[id].kd = self.kd_low
                else:
                    self.msg.motor_cmd[id].kp = self.kp_high
                    self.msg.motor_cmd[id].kd = self.kd_high
            self.msg.motor_cmd[id].q = self.all_motor_q[id]
            self.msg.motor_cmd[id].dq = 0.0
            self.msg.motor_cmd[id].tau = 0.0
        logger_mp.info("R1 A5 joint commands initialized.")

        # Debug mode: head goes to head_target_q, waist to zero, at startup.
        # Motion mode: nothing moves at startup; the head pose is applied in enter_manipulation().
        if not self.motion_mode:
            self.ctrl_head_and_waist_go_home()

        # initialize publish thread
        self.publish_thread = threading.Thread(target=self._ctrl_motor_state)
        self.ctrl_lock = threading.Lock()
        self.publish_thread.daemon = True
        self.publish_thread.start()

        logger_mp.info("Initialize R1_A5_ArmController OK!")

    def _set_arm_sdk_weight(self, weight):
        """Set the R1 arm_sdk blend weight, where mode_pr stores 0..100."""
        self.msg.mode_pr = int(np.clip(weight, 0.0, 1.0) * 100.0)

    def release_arm_sdk(self, duration=2.0):
        """Smoothly release R1 arm_sdk control back to ai_sport (blocking)."""
        if not self.motion_mode:
            return
        self.enter_locomotion(ramp=duration)
        t0 = time.time()
        while self.arm_sdk_weight > 0.0 and time.time() - t0 < duration + 1.0:
            time.sleep(0.02)

    # ---------------- motion mode: walk <-> manipulation ----------------
    def enter_manipulation(self, ramp=1.5, approach_time=3.0, approach_vel=0.8):
        """Take over from locomotion and return the measured arm pose used for calibration."""
        if not self.motion_mode:
            return None
        state = self.lowstate_buffer.GetData()
        if state is None or time.monotonic() - state.received_at > MANIPULATION_FEEDBACK_MAX_AGE:
            logger_mp.warning("Cannot enter MANIPULATION: robot joint feedback is stale.")
            return None
        waist_indices = (R1_A5_JointIndex.kWaistRollNotUsed, R1_A5_JointIndex.kWaistYaw)
        arm_q = np.array([state.motor_state[id].q for id in R1_A5_JointArmIndex])
        head_q = np.array([state.motor_state[id].q for id in R1_A5_JointHeadIndex])
        waist_q = np.array([state.motor_state[id].q for id in waist_indices])
        if not np.all(np.isfinite(np.concatenate((arm_q, head_q, waist_q)))):
            logger_mp.warning("Cannot enter MANIPULATION: robot joint feedback is invalid.")
            return None
        with self.ctrl_lock:
            self.q_target = arm_q
            self.tauff_target = np.zeros(10)
            for id, q in zip(waist_indices, waist_q):
                self.msg.motor_cmd[id].q = q
            self._head_cmd = head_q
            self._head_tracking_origin = self._head_cmd.copy()
            for idx, id in enumerate(R1_A5_JointHeadIndex):
                self.msg.motor_cmd[id].q = self._head_cmd[idx]
            self._head_active = True
            self._tracked_head_expires_at = 0.0
            self._approach_vel = approach_vel
            self._approach_until = time.time() + ramp + approach_time
            self.arm_sdk_ramp_rate = 1.0 / max(ramp, 0.1)
            self.arm_sdk_weight_target = 1.0
        logger_mp.info("[R1_A5_ArmController] MANIPULATION: taking over arms (arm_sdk -> 100%)")
        return arm_q

    def enter_locomotion(self, ramp=1.5):
        """Hand the arms back to the locomotion controller."""
        if not self.motion_mode:
            return
        with self.ctrl_lock:
            self.arm_sdk_ramp_rate = 1.0 / max(ramp, 0.1)
            self.arm_sdk_weight_target = 0.0
            self._tracked_head_expires_at = 0.0
        logger_mp.info("[R1_A5_ArmController] LOCOMOTION: releasing arms (arm_sdk -> 0%)")

    def arms_controlled(self):
        """True when the program fully owns the arms."""
        return self.arm_sdk_weight >= 0.999

    def _subscribe_motor_state(self):
        while True:
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                lowstate = R1_A5_LowState()
                for id in range(R1_A5_Num_Motors):
                    lowstate.motor_state[id].q  = msg.motor_state[id].q
                    lowstate.motor_state[id].dq = msg.motor_state[id].dq
                self.lowstate_buffer.SetData(lowstate)
                self.mode_machine = msg.mode_machine
                self.lowstate_sub_ready = True
            time.sleep(0.002)

    def clip_arm_q_target(self, target_q, velocity_limit):
        current_q = self.get_current_dual_arm_q()
        delta = target_q - current_q
        motion_scale = np.max(np.abs(delta)) / (velocity_limit * self.control_dt)
        cliped_arm_q_target = current_q + delta / max(motion_scale, 1.0)
        return cliped_arm_q_target

    def ctrl_head_and_waist_go_home(self, duration = 3.0):
        '''Linearly move the head and available waist joints to zero at startup.'''
        logger_mp.info(f"[R1_A5_ArmController] head -> pitch {self.head_target_q[0]:.4f}, yaw {self.head_target_q[1]:.4f} rad; waist -> zero...")
        waist_indices = (
            R1_A5_JointIndex.kWaistRollNotUsed,
            R1_A5_JointIndex.kWaistYaw,
        )
        start_head_q = self.get_current_head_q()
        start_waist_q = self.all_motor_q[[id.value for id in waist_indices]]
        steps = max(1, int(duration / self.control_dt))
        for step in range(1, steps + 1):
            scale = 1.0 - step / steps
            head_q = self.head_target_q + (start_head_q - self.head_target_q) * scale
            waist_q = start_waist_q * scale
            for idx, id in enumerate(R1_A5_JointHeadIndex):
                self.msg.motor_cmd[id].q = head_q[idx]
            for idx, id in enumerate(waist_indices):
                self.msg.motor_cmd[id].q = waist_q[idx]
            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)
            time.sleep(self.control_dt)
        logger_mp.info(f"[R1_A5_ArmController] head at {np.round(self.get_current_head_q(), 4)} rad, waist zero OK!")

    def _ctrl_motor_state(self):
        while True:
            start_time = time.time()

            with self.ctrl_lock:
                arm_q_target     = self.q_target
                arm_tauff_target = self.tauff_target

                if self.simulation_mode:
                    cliped_arm_q_target = arm_q_target
                else:
                    vel = self.arm_velocity_limit
                    if time.time() < self._approach_until:
                        vel = min(vel, self._approach_vel)
                    cliped_arm_q_target = self.clip_arm_q_target(arm_q_target, velocity_limit = vel)

                for idx, id in enumerate(R1_A5_JointArmIndex):
                    self.msg.motor_cmd[id].q = cliped_arm_q_target[idx]
                    self.msg.motor_cmd[id].dq = 0
                    self.msg.motor_cmd[id].tau = arm_tauff_target[idx]

                if self.motion_mode:
                    # A stale XR sample freezes the last commanded angle, even if the XR loop stalls.
                    if self._head_active and (
                        not self.head_tracking or time.monotonic() < self._tracked_head_expires_at
                    ):
                        head_target = self._tracked_head_q if self.head_tracking else self.head_target_q
                        step = (HEAD_TRACKING_SPEED if self.head_tracking else 0.4) * self.control_dt
                        self._head_cmd = self._head_cmd + np.clip(head_target - self._head_cmd, -step, step)
                        for idx, id in enumerate(R1_A5_JointHeadIndex):
                            self.msg.motor_cmd[id].q = self._head_cmd[idx]
                    # arm_sdk blend weight ramp
                    dw = self.arm_sdk_ramp_rate * self.control_dt
                    self.arm_sdk_weight = float(np.clip(self.arm_sdk_weight_target, self.arm_sdk_weight - dw, self.arm_sdk_weight + dw))
                    self._set_arm_sdk_weight(self.arm_sdk_weight)
                    if self.arm_sdk_weight == 0.0:
                        self._head_active = False

                self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)

            current_time = time.time()
            all_t_elapsed = current_time - start_time
            sleep_time = max(0, (self.control_dt - all_t_elapsed))
            time.sleep(sleep_time)

    def ctrl_dual_arm(self, q_target, tauff_target):
        '''Set control target values q & tau of the left and right arm motors.'''
        with self.ctrl_lock:
            self.q_target = q_target
            self.tauff_target = tauff_target

    def ctrl_head_tracking(self, offset, received_at):
        """Apply fresh pitch and yaw offsets during manipulation."""
        with self.ctrl_lock:
            if self.head_tracking and self.motion_mode and self.arm_sdk_weight_target > 0.0:
                self._tracked_head_q = np.clip(self._head_tracking_origin + offset, -HEAD_TARGET_LIMIT, HEAD_TARGET_LIMIT)
                self._tracked_head_expires_at = received_at + HEAD_POSE_MAX_AGE

    def get_mode_machine(self):
        '''Return current dds mode machine.'''
        if self.mode_machine is None:
            raise RuntimeError("R1-A5 low state is not ready.")
        return self.mode_machine

    def get_current_motor_q(self):
        '''Return current state q of all body motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in R1_A5_JointIndex])

    def get_current_dual_arm_q(self):
        '''Return current state q of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in R1_A5_JointArmIndex])

    def get_current_dual_arm_dq(self):
        '''Return current state dq of the left and right arm motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].dq for id in R1_A5_JointArmIndex])

    def get_current_head_q(self):
        '''Return current state q of the head pitch/yaw motors.'''
        return np.array([self.lowstate_buffer.GetData().motor_state[id].q for id in R1_A5_JointHeadIndex])

    def ctrl_dual_arm_go_home(self):
        '''Move both the left and right arms of the robot to their home position by setting the target joint angles (q) and torques (tau) to zero.'''
        if self.motion_mode and self.arm_sdk_weight == 0.0 and self.arm_sdk_weight_target == 0.0:
            logger_mp.info("[R1_A5_ArmController] arms are with the locomotion controller, nothing to home.")
            return
        logger_mp.info("[R1_A5_ArmController] ctrl_dual_arm_go_home start...")
        max_attempts = 100
        current_attempts = 0
        with self.ctrl_lock:
            self.q_target = np.zeros(10)
            # self.tauff_target = np.zeros(10)
        tolerance = 0.05  # Tolerance threshold for joint angles to determine "close to zero", can be adjusted based on your motor's precision requirements
        reached_home = False
        while current_attempts < max_attempts:
            current_q = self.get_current_dual_arm_q()
            if np.all(np.abs(current_q) < tolerance):
                reached_home = True
                logger_mp.info("[R1_A5_ArmController] both arms have reached the home position.")
                break
            current_attempts += 1
            time.sleep(0.05)
        if not reached_home:
            logger_mp.warning("[R1_A5_ArmController] timed out while returning arms home.")
        # Always release the overlay on shutdown, even when homing times out.
        self.release_arm_sdk()

    def set_arm_velocity_limit(self, velocity_limit = 30.0):
        '''Set the arm joint velocity limit in radians per second.'''
        velocity_limit = float(velocity_limit)
        if not np.isfinite(velocity_limit) or velocity_limit <= 0.0:
            raise ValueError("arm_velocity_limit must be a positive finite value.")
        self.arm_velocity_limit = velocity_limit

    def _Is_weak_motor(self, motor_index):
        weak_motors = [
            R1_A5_JointIndex.kLeftAnklePitch.value,
            R1_A5_JointIndex.kRightAnklePitch.value,
            # Left arm
            R1_A5_JointIndex.kLeftShoulderPitch.value,
            R1_A5_JointIndex.kLeftShoulderRoll.value,
            R1_A5_JointIndex.kLeftShoulderYaw.value,
            R1_A5_JointIndex.kLeftElbow.value,
            # Right arm
            R1_A5_JointIndex.kRightShoulderPitch.value,
            R1_A5_JointIndex.kRightShoulderRoll.value,
            R1_A5_JointIndex.kRightShoulderYaw.value,
            R1_A5_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in weak_motors

    def _Is_wrist_motor(self, motor_index):
        wrist_motors = [
            R1_A5_JointIndex.kLeftWristRoll.value,
            R1_A5_JointIndex.kRightWristRoll.value,
        ]
        return motor_index.value in wrist_motors

    def _Is_medium_arm_motor(self, motor_index):
        medium_arm_motors = [
            R1_A5_JointIndex.kLeftShoulderYaw.value,
            R1_A5_JointIndex.kLeftElbow.value,
            R1_A5_JointIndex.kRightShoulderYaw.value,
            R1_A5_JointIndex.kRightElbow.value,
        ]
        return motor_index.value in medium_arm_motors

class R1_A5_JointArmIndex(IntEnum):
    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26

class R1_A5_JointHeadIndex(IntEnum):
    kHeadPitch = 29
    kHeadYaw = 30

class R1_A5_JointIndex(IntEnum):
    # Left leg
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5

    # Right leg
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11

    kWaistRollNotUsed = 12
    kWaistYaw = 13
    kWaistPitchNotUsed = 14

    # Left arm
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitchNotUsed = 20
    kLeftWristyawNotUsed = 21

    # Right arm
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitchNotUsed = 27
    kRightWristYawNotUsed = 28

    # Head
    kHeadPitch = 29
    kHeadYaw = 30

    # not used
    kNotUsedJoint0 = 31
    kNotUsedJoint1 = 32
    kNotUsedJoint2 = 33
    kNotUsedJoint3 = 34

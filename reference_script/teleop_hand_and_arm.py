"""Quest 3 teleoperation of Unitree R1_A5 for Robot Hub.

Launched by backend/robot_teleoperation.py (cwd: xr_teleop/teleop). Fixed setup:
  * R1_A5 arms, custom ST3215 grippers on one serial bus (right; optional
    left), each closed by the trigger on that side, Quest controllers, immersive view
    (D415 head camera + gripper camera side by side, from the teleimager server);
  * locomotion mode: the robot keeps the Unitree balance controller.
    WALK: left stick moves, right stick turns. X toggles MANIPULATION (robot
    stops, arms follow the controllers through rt/arm_sdk). A quits.
    Both sticks pressed for 1 s: Damp (robot goes limp; only when supported);
  * start/stop come from the backend over IPC (CMD_START / CMD_STOP); the
    Robot Hub gripper panel moves a gripper over IPC (CMD_GRIPPER) until that
    side's trigger moves again.
"""
import argparse
import os
import sys
import time
from multiprocessing import Value, Array, Lock

import logging_mp
logging_mp.basicConfig(level=logging_mp.INFO)
logger_mp = logging_mp.getLogger(__name__)

# Everything imported below lives in this repository: gripper.py next to this
# script, the teleop package, televuer, teleimager and the R1 URDF in xr_teleop/.
# Put them first so they win over editable installs in the Conda env.
current_dir = os.path.dirname(os.path.abspath(__file__))
xr_teleop_root = os.path.join(os.path.dirname(current_dir), "xr_teleop")
for dependency_path in reversed((
    current_dir,
    os.path.join(xr_teleop_root, "teleop", "televuer", "src"),
    os.path.join(xr_teleop_root, "teleop", "teleimager", "src"),
    xr_teleop_root,
)):
    if dependency_path in sys.path:
        sys.path.remove(dependency_path)
    sys.path.insert(0, dependency_path)

from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # dds
from televuer import TeleVuerWrapper
from teleimager.image_client import ImageClient
from teleop.robot_control.robot_arm import R1_A5_ArmController
from teleop.robot_control.robot_arm_ik import R1_A5_ArmIK
from teleop.robot_control.robot_gripper_st3215 import ST3215_Gripper_Controller
from teleop.utils.ipc import IPC_Server
from teleop.utils.motion_switcher import R1LocoClientWrapper
from teleop.utils.xr_layout import compose_side_by_side, SIDE_BY_SIDE_SHAPE

# state set by IPC commands
START = False  # robot follows the operator
STOP = False   # exit
READY = False  # initialised, waiting for START
GRIPPER_CTRL = None  # set once the grippers answer; serves CMD_GRIPPER from Robot Hub


def on_press(key):
    global STOP, START
    if key == 'r':
        START = True
    elif key == 'q':
        START = False
        STOP = True
    else:
        logger_mp.warning(f"[on_press] {key} has no action.")


def on_request(msg: dict) -> dict:
    """IPC commands with a payload: CMD_GRIPPER from the Robot Hub gripper panel."""
    if msg.get("cmd") != "CMD_GRIPPER":
        raise ValueError(f"cmd not supported: {msg.get('cmd')}")
    if GRIPPER_CTRL is None:
        raise RuntimeError("Grippers are not initialised yet")
    return GRIPPER_CTRL.handle_ipc(msg)


def get_state() -> dict:
    """Heartbeat state published over IPC."""
    return {"START": START, "STOP": STOP, "READY": READY}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--frequency', type=float, default=30.0, help='control loop frequency (Hz)')
    parser.add_argument('--gripper-side', type=str, choices=['left', 'right'], default='right', help='arm carrying the ST3215 gripper')
    parser.add_argument('--gripper-port', type=str, default='/dev/ttyACM0', help='serial port of the servo bus adapter')
    parser.add_argument('--gripper-id', type=int, default=6, help='ST3215 servo id')
    parser.add_argument('--second-gripper-id', type=int, default=None,
                        help='ST3215 servo id of a gripper on the other arm (same serial bus); omit for one gripper')
    parser.add_argument('--img-server-ip', type=str, required=True, help='IP of the teleimager server and of the Quest web page')
    parser.add_argument('--network-interface', type=str, required=True, help='network interface to the robot, e.g. enp4s0')
    parser.add_argument('--head-pose', type=float, nargs=2, default=None, metavar=('PITCH', 'YAW'),
                        help='head pose in rad held in MANIPULATION: motor 29 (pitch), motor 30 (yaw). Default: zero')
    args = parser.parse_args()
    logger_mp.debug(f"args: {args}")

    img_client = None
    try:
        ChannelFactoryInitialize(0, networkInterface=args.network_interface)

        ipc_server = IPC_Server(on_press=on_press, get_state=get_state, on_request=on_request)
        ipc_server.start()

        # cameras: the head image (plus the gripper camera, side by side) is sent to the headset
        img_client = ImageClient(host=args.img_server_ip, request_bgr=True)
        camera_config = img_client.get_cam_config()
        logger_mp.debug(f"Camera config: {camera_config}")
        head_cfg = camera_config['head_camera']
        xr_need_local_img = head_cfg['enable_zmq'] and not head_cfg['enable_webrtc']
        wrist_topic = f"{args.gripper_side}_wrist_camera"
        xr_side_by_side = (xr_need_local_img and not head_cfg['binocular']
                           and camera_config.get(wrist_topic, {}).get('enable_zmq', False))
        xr_img_shape = SIDE_BY_SIDE_SHAPE if xr_side_by_side else head_cfg['image_shape']

        def get_wrist_frame():
            return img_client.get_right_wrist_frame() if args.gripper_side == 'right' else img_client.get_left_wrist_frame()

        def show_in_xr():
            head_img = img_client.get_head_frame()
            if head_img.bgr is None:
                return
            if xr_side_by_side:
                wrist_img = get_wrist_frame()
                tv_wrapper.render_to_xr(compose_side_by_side(head_img.bgr, wrist_img.bgr if wrist_img is not None else None))
            else:
                tv_wrapper.render_to_xr(head_img.bgr)

        # televuer: controller poses from the Quest, camera image to the Quest
        tv_wrapper = TeleVuerWrapper(use_hand_tracking=False,
                                     binocular=head_cfg['binocular'],
                                     img_shape=xr_img_shape,
                                     display_mode='immersive',
                                     zmq=head_cfg['enable_zmq'],
                                     webrtc=head_cfg['enable_webrtc'],
                                     webrtc_url=f"https://{args.img_server_ip}:{head_cfg['webrtc_port']}/offer",
                                     arm_reference_mode="head_yaw")

        loco_wrapper = R1LocoClientWrapper()
        xr_motion_data_ready = Value('b', False, lock=True)  # whether XR controller data has arrived

        arm_ik = R1_A5_ArmIK()
        arm_ctrl = R1_A5_ArmController(motion_mode=True, head_target_q=args.head_pose)

        # grippers: each Quest trigger 0..10 -> the ST3215 on that arm
        left_gripper_value = Value('d', 10.0, lock=True)   # 10 = open
        right_gripper_value = Value('d', 10.0, lock=True)
        dual_gripper_data_lock = Lock()
        dual_gripper_state_array = Array('d', 2, lock=False)
        dual_gripper_action_array = Array('d', 2, lock=False)
        grippers = {args.gripper_side: args.gripper_id}
        if args.second_gripper_id is not None:
            grippers['left' if args.gripper_side == 'right' else 'right'] = args.second_gripper_id
        gripper_ctrl = ST3215_Gripper_Controller(left_gripper_value, right_gripper_value, dual_gripper_data_lock,
                                                 dual_gripper_state_array, dual_gripper_action_array,
                                                 grippers=grippers, port=args.gripper_port,
                                                 input_range=(0.0, 10.0), xr_motion_data_ready_in=xr_motion_data_ready)
        GRIPPER_CTRL = gripper_ctrl

        logger_mp.info("----------------------------------------------------------------")
        logger_mp.info("🟢  Waiting for 'Start robot tracking' (CMD_START) from Robot Hub.")
        logger_mp.info("⚠️  IMPORTANT: Please keep your distance and stay safe.")
        READY = True
        while not START and not STOP:
            time.sleep(0.033)
            if xr_need_local_img:
                show_in_xr()

        logger_mp.info("---------------------🚀start Tracking🚀-------------------------")
        mode, x_prev, damp_t0 = "walk", False, None
        logger_mp.info("========== MODE: WALK (left stick: move, right stick: turn, X: switch to MANIPULATION, A: quit) ==========")

        while not STOP:
            start_time = time.time()
            if xr_need_local_img:
                show_in_xr()

            tele_data = tv_wrapper.get_tele_data()
            with left_gripper_value.get_lock():
                left_gripper_value.value = tele_data.left_ctrl_triggerValue
            with right_gripper_value.get_lock():
                right_gripper_value.value = tele_data.right_ctrl_triggerValue
            with xr_motion_data_ready.get_lock():
                xr_motion_data_ready.value = tele_data.motion_data_ready

            # A (right controller): quit
            if tele_data.right_ctrl_aButton:
                START = False
                STOP = True
            # X (left controller): toggle WALK <-> MANIPULATION on the rising edge
            x_pressed = bool(tele_data.left_ctrl_aButton)
            if x_pressed and not x_prev:
                if mode == "walk":
                    loco_wrapper.Stop()
                    arm_ctrl.enter_manipulation()
                    mode = "manip"
                else:
                    arm_ctrl.enter_locomotion()
                    mode = "walk"
                logger_mp.info(f"========== MODE: {'MANIPULATION (arms follow controllers, robot stopped)' if mode == 'manip' else 'WALK (sticks drive the robot)'} ==========")
            x_prev = x_pressed
            # both thumbsticks pressed for 1 s: Damp (robot goes limp, only when it is supported!)
            if tele_data.left_ctrl_thumbstick and tele_data.right_ctrl_thumbstick:
                damp_t0 = damp_t0 or time.time()
                if time.time() - damp_t0 > 1.0:
                    logger_mp.warning("Both thumbsticks held: DAMP")
                    loco_wrapper.Damp()
                    START = False
                    STOP = True
            else:
                damp_t0 = None
            if mode == "walk":
                loco_wrapper.MoveFromSticks(tele_data.left_ctrl_thumbstickValue, tele_data.right_ctrl_thumbstickValue)

            # IK runs every cycle so MANIPULATION starts from a warm solution
            current_lr_arm_q = arm_ctrl.get_current_dual_arm_q()
            current_lr_arm_dq = arm_ctrl.get_current_dual_arm_dq()
            time_ik_start = time.time()
            sol_q, sol_tauff = arm_ik.solve_ik(tele_data.left_wrist_pose, tele_data.right_wrist_pose, current_lr_arm_q, current_lr_arm_dq)
            logger_mp.debug(f"ik:\t{round(time.time() - time_ik_start, 6)}")
            if mode == "manip":
                arm_ctrl.ctrl_dual_arm(sol_q, sol_tauff)

            sleep_time = max(0, (1 / args.frequency) - (time.time() - start_time))
            time.sleep(sleep_time)

    except KeyboardInterrupt:
        logger_mp.info("⛔ KeyboardInterrupt, exiting program...")
    except Exception:
        import traceback
        logger_mp.error(traceback.format_exc())
    finally:
        try:
            if 'loco_wrapper' in dir():
                loco_wrapper.Stop()
        except Exception as e:
            logger_mp.error(f"Failed to stop locomotion: {e}")
        try:
            arm_ctrl.ctrl_dual_arm_go_home()
        except Exception as e:
            logger_mp.error(f"Failed to ctrl_dual_arm_go_home: {e}")
        try:
            ipc_server.stop()
        except Exception as e:
            logger_mp.error(f"Failed to stop ipc server: {e}")
        try:
            if img_client is not None:
                img_client.close()
        except Exception as e:
            logger_mp.error(f"Failed to close image client: {e}")
        try:
            tv_wrapper.close()
        except Exception as e:
            logger_mp.error(f"Failed to close televuer wrapper: {e}")
        logger_mp.info("✅ Finally, exiting program.")
        exit(0)

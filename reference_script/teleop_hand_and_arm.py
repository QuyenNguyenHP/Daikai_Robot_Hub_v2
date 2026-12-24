"""Quest 3 teleoperation of Unitree R1_A5 for Robot Hub.

Launched by backend/features/teleoperation/service.py (cwd: xr_teleop/teleop). Fixed setup:
  * R1_A5 arms, custom ST3215 grippers on one serial bus (right; optional
    left), each closed at rest and opened by pulling the trigger on that side,
    Quest controllers and up to two video feeds from the teleimager server;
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
from teleop.utils.head_tracking import RelativeHeadTracking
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
    parser.add_argument('--xr-cameras', type=str, default=None,
                        help='up to two comma-separated topics, left to right. '
                             'Use --xr-cameras= for no video. Default: head + gripper camera')
    parser.add_argument('--max-vx', type=float, default=R1LocoClientWrapper.MAX_VX,
                        help='forward/back speed in m/s at full left-stick travel (Robot Hub passes the Console value)')
    parser.add_argument('--max-vy', type=float, default=R1LocoClientWrapper.MAX_VY,
                        help='sideways speed in m/s at full left-stick travel (Robot Hub passes the Console value)')
    parser.add_argument('--max-vyaw', type=float, default=R1LocoClientWrapper.MAX_VYAW,
                        help='turn speed in rad/s at full right-stick travel (Robot Hub passes the Console value)')
    parser.add_argument('--head-pose', type=float, nargs=2, default=None, metavar=('PITCH', 'YAW'),
                        help='fixed head pose when head tracking is disabled: motor 29 (pitch), motor 30 (yaw), in rad')
    head_options = parser.add_mutually_exclusive_group()
    head_options.add_argument('--head-tracking', action='store_true', default=True,
                              help='follow headset pitch and yaw in MANIPULATION (default)')
    head_options.add_argument('--no-head-tracking', action='store_false', dest='head_tracking',
                              help='hold the neutral head pose in MANIPULATION')
    args = parser.parse_args()
    logger_mp.debug(f"args: {args}")

    img_client = None
    try:
        ChannelFactoryInitialize(0, networkInterface=args.network_interface)

        ipc_server = IPC_Server(on_press=on_press, get_state=get_state, on_request=on_request)
        ipc_server.start()

        xr_topics = ['head_camera', f"{args.gripper_side}_wrist_camera"]
        if args.xr_cameras is not None:
            xr_topics = args.xr_cameras.split(',') if args.xr_cameras else []
        video_options = {'display_mode': 'pass-through'}
        if xr_topics:
            img_client = ImageClient(host=args.img_server_ip, request_bgr=True)
            camera_config = img_client.get_cam_config()
            logger_mp.debug(f"Camera config: {camera_config}")
            xr_topics = [t for t in xr_topics if camera_config.get(t, {}).get('enable_zmq', False)][:2]
            if not xr_topics:
                raise RuntimeError(f"None of the selected cameras ({args.xr_cameras}) is served by the image server.")
            first_camera = camera_config[xr_topics[0]]
            video_options = {
                'display_mode': 'immersive',
                'zmq': True,
                'binocular': len(xr_topics) == 1 and bool(first_camera.get('binocular', False)),
                'img_shape': SIDE_BY_SIDE_SHAPE if len(xr_topics) == 2 else first_camera['image_shape'],
            }
        logger_mp.info(f"Headset view: {' | '.join(xr_topics) or 'no robot video'}")
        XR_LABELS = {'head_camera': 'HEAD D415', 'robot_camera': 'ROBOT CAMERA',
                     'left_wrist_camera': 'GRIPPER', 'right_wrist_camera': 'GRIPPER'}

        def show_in_xr():
            frames = [img_client.get_frame(t) for t in xr_topics]
            images = [f.bgr if f is not None else None for f in frames]
            if all(img is None for img in images):
                return
            if len(images) == 2:
                tv_wrapper.render_to_xr(compose_side_by_side(images[0], images[1],
                                                             XR_LABELS.get(xr_topics[0], xr_topics[0]),
                                                             XR_LABELS.get(xr_topics[1], xr_topics[1])))
            elif images[0] is not None:
                tv_wrapper.render_to_xr(images[0])

        # Quest poses are available with or without robot video.
        tv_wrapper = TeleVuerWrapper(use_hand_tracking=False,
                                     arm_reference_mode="head_yaw",
                                     lock_arm_reference=True,
                                     **video_options)

        loco_wrapper = R1LocoClientWrapper(max_vx=args.max_vx, max_vy=args.max_vy, max_vyaw=args.max_vyaw)
        logger_mp.info(f"Locomotion max speed: {args.max_vx} m/s forward/back, {args.max_vy} m/s sideways, "
                       f"{args.max_vyaw} rad/s turn")
        xr_motion_data_ready = Value('b', False, lock=True)  # whether XR controller data has arrived

        arm_ik = R1_A5_ArmIK()
        arm_ctrl = R1_A5_ArmController(motion_mode=True, head_target_q=args.head_pose,
                                       head_tracking=args.head_tracking)

        # grippers: each Quest trigger 0..10 -> the ST3215 on that arm
        # (10 = trigger released = gripper closed; pulling the trigger opens it)
        left_gripper_value = Value('d', 10.0, lock=True)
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
                                                 input_range=(0.0, 10.0), trigger_opens=True,
                                                 xr_motion_data_ready_in=xr_motion_data_ready)
        GRIPPER_CTRL = gripper_ctrl

        logger_mp.info("----------------------------------------------------------------")
        logger_mp.info("🟢  Waiting for 'Start robot tracking' (CMD_START) from Robot Hub.")
        logger_mp.info("⚠️  IMPORTANT: Please keep your distance and stay safe.")
        READY = True
        while not START and not STOP:
            time.sleep(0.033)
            if img_client is not None:
                show_in_xr()

        logger_mp.info("---------------------🚀start Tracking🚀-------------------------")
        head_tracking = None
        mode, x_prev, damp_t0 = "walk", False, None
        logger_mp.info("========== MODE: WALK (left stick: move, right stick: turn, X: switch to MANIPULATION, A: quit) ==========")

        while not STOP:
            start_time = time.time()
            if img_client is not None:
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
            if x_pressed and not x_prev and not STOP:
                if mode == "walk":
                    tele_data = tv_wrapper.get_tele_data(recenter_arm_reference=True)
                    starting_head = RelativeHeadTracking()
                    head_offset = starting_head.update(
                        tele_data.head_pose, tele_data.head_pose_received_at, time.monotonic()
                    )
                    if not tele_data.arm_pose_ready or head_offset is None:
                        logger_mp.warning("MANIPULATION needs fresh Quest headset and controller poses. Press X again once ready.")
                    else:
                        loco_wrapper.Stop()
                        arm_reference_q = arm_ctrl.enter_manipulation()
                        if arm_reference_q is not None:
                            arm_ik.reset_filter()
                            head_tracking = starting_head if args.head_tracking else None
                            mode = "manip"
                            logger_mp.info("MANIPULATION: arms follow controller poses in the fixed Quest frame.")
                else:
                    arm_ctrl.enter_locomotion()
                    head_tracking = None
                    mode = "walk"
                    logger_mp.info("========== MODE: WALK (sticks drive the robot) ==========")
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

            if head_tracking is not None and not STOP:
                head_offset = head_tracking.update(tele_data.head_pose, tele_data.head_pose_received_at, time.monotonic())
                if head_offset is not None:
                    arm_ctrl.ctrl_head_tracking(head_offset, tele_data.head_pose_received_at)

            if mode == "manip" and tele_data.arm_pose_ready and not STOP:
                current_lr_arm_q = arm_ctrl.get_current_dual_arm_q()
                current_lr_arm_dq = arm_ctrl.get_current_dual_arm_dq()
                time_ik_start = time.time()
                sol_q, sol_tauff = arm_ik.solve_ik(
                    tele_data.left_wrist_pose, tele_data.right_wrist_pose, current_lr_arm_q, current_lr_arm_dq
                )
                logger_mp.debug(f"ik:\t{round(time.time() - time_ik_start, 6)}")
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

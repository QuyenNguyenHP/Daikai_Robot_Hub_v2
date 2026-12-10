# `teleop_hand_and_arm.py` parameters

Quest 3 teleoperation of the Unitree R1_A5 for Robot Hub. The web page
(Teleoperation → Launch) starts it through `backend/robot_teleoperation.py`;
there is normally no reason to run it by hand.

The script supports a single setup, fixed in the code:

- R1_A5 arms and the custom ST3215 gripper (`reference_script/gripper.py`).
- Quest controllers in immersive view: D415 head camera and gripper camera side
  by side, served by `xr_teleop/teleop/teleimager`.
- Locomotion mode: the Unitree balance controller stays active, and the arms are
  blended in through `rt/arm_sdk`. Debug mode is never entered.
- Start and stop come from the backend over IPC (`CMD_START` / `CMD_STOP`).
  There are no keyboard controls.

## Arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `--network-interface` | required | Ethernet interface to the robot (192.168.123.x), e.g. `enp4s0` |
| `--img-server-ip` | required | IP of the camera server, which is also the Wi-Fi IP the Quest opens |
| `--head-pose PITCH YAW` | `0 0` | Head pose in rad (motor 29, motor 30) held in MANIPULATION, within ±0.6 |
| `--gripper-side` | `right` | Arm carrying the gripper. Also picks which wrist camera is shown |
| `--gripper-port` | `/dev/ttyACM0` | Serial port of the servo bus adapter |
| `--gripper-id` | `6` | ST3215 servo id |
| `--second-gripper-id` | none | ST3215 servo id of a gripper on the other arm, same bus (Robot Hub passes `4` when it answers). Each trigger drives the gripper on its side |
| `--frequency` | `30` | Control loop frequency (Hz) |

Vuer parses `--help` before this script does, so `--help` shows Vuer's options
instead of these.

## Quest controls (after Start robot tracking)

| Input | Action |
| --- | --- |
| Left stick | WALK: forward/back up to 0.5 m/s, sideways up to 0.4 m/s |
| Right stick (x) | WALK: turn up to 0.9 rad/s |
| Right trigger | Gripper: 0 = closed, fully pressed = open |
| X | Toggle WALK ↔ MANIPULATION (robot stops, arms follow the controllers) |
| A | Quit (arms go home, arm_sdk released) |
| Both sticks pressed for 1 s | Damp: the robot goes limp. Use only when it is supported |

The stick speeds and the 12% deadzone are set in
`xr_teleop/teleop/utils/motion_switcher.py` (`R1LocoClientWrapper`).

## Manual run (debugging only)

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate xr_teleoperate
cd ~/Daikai_Robot_Hub_v2/xr_teleop/teleop/teleimager
PYTHONPATH=$PWD/src python -m teleimager.image_server --rs &     # camera server
cd ~/Daikai_Robot_Hub_v2/xr_teleop/teleop                         # URDF paths resolve from here
python ../../reference_script/teleop_hand_and_arm.py \
  --network-interface enp4s0 --img-server-ip <wifi-ip> --head-pose 0.0135 0.1204
```

Without the backend, tracking only starts after an IPC `CMD_START`, so use the
web page for real operation.

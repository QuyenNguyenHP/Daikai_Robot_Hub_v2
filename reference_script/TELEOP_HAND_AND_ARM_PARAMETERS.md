# `teleop_hand_and_arm.py` parameters

Quest 3 teleoperation of the Unitree R1_A5 for Robot Hub. The web page
(Teleoperation → Launch) starts it through `backend/features/teleoperation/service.py`;
there is normally no reason to run it by hand.

The script supports a single setup, fixed in the code:

- R1_A5 arms and the custom ST3215 gripper (`reference_script/gripper.py`).
- Quest controllers with zero, one, or two robot video feeds. The default is
  D415 and gripper camera side by side, served by `xr_teleop/teleop/teleimager`.
- Locomotion mode: the Unitree balance controller stays active, and the arms are
  blended in through `rt/arm_sdk`. Debug mode is never entered.
- Start and stop come from the backend over IPC (`CMD_START` / `CMD_STOP`).
  There are no keyboard controls.

## Arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `--network-interface` | required | Ethernet interface to the robot (192.168.123.x), e.g. `enp4s0` |
| `--img-server-ip` | required | IP of the camera server, which is also the Wi-Fi IP the Quest opens |
| `--xr-cameras` | D415 and gripper | Up to two comma-separated topics. Use `--xr-cameras=` for a session without robot video. |
| `--head-pose PITCH YAW` | `0 0` | Fixed pose with tracking disabled. Pitch ±0.62832 rad, yaw ±2.0071 rad. |
| `--head-tracking` / `--no-head-tracking` | on | Follow the Quest viewing direction in MANIPULATION. To disable in Robot Hub, set `XR_TELEOP_HEAD_TRACKING=0`. |
| `--gripper-side` | `right` | Arm carrying the gripper. Also picks which wrist camera is shown |
| `--gripper-port` | `/dev/ttyACM0` | Serial port of the servo bus adapter |
| `--gripper-id` | `6` | ST3215 servo id |
| `--second-gripper-id` | none | ST3215 servo id of a gripper on the other arm, same bus (Robot Hub passes `4` when it answers). Each trigger drives the gripper on its side |
| `--frequency` | `30` | Control loop frequency (Hz) |

Vuer parses `--help` before this script does, so `--help` shows Vuer's options
instead of these.

Enter XR and press **Start robot tracking**. When entering MANIPULATION with
**X**, look straight ahead and align your arms with the robot. The headset
position and heading at entry define a fixed frame for both controllers.
The arms approach the controller poses even if the controllers stay still.
Neck tracking starts at the measured neck pose. The R1 A5 URDF limits the
absolute targets to ±0.62832 rad in pitch and ±2.0071 rad in yaw.
Tracking speed is limited to 1.0 rad/s per joint. If headset updates stop,
the neck holds the last commanded angle while MANIPULATION owns it.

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

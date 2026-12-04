# RealSense camera and hand control over ROS2

Robot Hub follows the perception flow in `/home/daikai/r1-autonav-project/v2`.
The ROS camera publishes once; Console, Autonomous Walk and hand recognition
consume those topics. RealSense is now the default camera source. The optional
robot stereo/RTP source remains selectable; `R1_CAMERA_SOURCE=stereo` restores
that startup default. The `d415` API source identifier now means ROS2 RealSense,
and never opens `pyrealsense2` in the web backend.

## Start from the UI

1. Open **System Services → RealSense · ROS2**, then press **Start ROS2 camera**.
2. Wait for **RGB live**. Console Vision and Autonomous Walk use this camera;
   stop their views/walk before stopping the camera in System Services.
3. Open **Autonomous Walk** and scroll to the **Hand Control** panel at the bottom.
4. Enable robot locomotion through the existing controls. **Hand Control Enable**
   requires a live ROS2 camera and FSM **811**. This single button starts both
   recognition and real movement control; no separate recognition button or
   hardware checkbox is needed. Keep the remote stop ready before enabling.
5. **Stop gesture control** ends the movement session and its recognition process.
   Leaving/hiding the page also ends the session. The camera stays on until
   stopped in System Services. No ROS2/Hand Control panel is shown in Console.

The combined `/api/robot/hand-control/enable` endpoint checks FSM through a fresh,
independent read, and the command stream checks exact FSM 811 again at startup
and periodically. Legacy dry-run API endpoints remain available for diagnostics.

| Gesture | Requested movement |
| --- | --- |
| Open_Palm | Forward, default 0.4 m/s |
| Thumb_Down | Backward, default 0.4 m/s |
| Pointing_Down | Backward, default 0.4 m/s |
| Pointing_Up | Turn right, default 0.4 rad/s |
| Closed_Fist in either hand | Zero velocity immediately at the next control update |
| Thumb up | Zero velocity and clear the saved direction |
| Fresh frame with no hand | Keep the saved direction, if one was accepted |
| Conflicting, unknown, low-confidence or stale result | Zero velocity and clear the saved direction |

A direction takes effect on the first valid detection from a fresh frame.
The index-down gesture uses the direction and shape of the hand landmarks in the camera image.
Once accepted, the direction stays active while fresh results report no hand.
Each session starts at zero. The velocity controller passes through zero before reversing. RGB/result
age must be within 0.4 seconds. A browser lease expires after 2 seconds without
heartbeats; hiding the tab/leaving the page requests stop. Refreshing a status
file or receiving a delayed inference result cannot renew image freshness.

Gesture control and Autonomous Walk, arm actions, teleoperation, polishing and
Development commands are mutually excluded through the Hub. The shared controller
checks live FSM before starting hardware motion and every second while gesture
control runs. An RPC error ends the session and requires an explicit restart;
movement commands are not retried after timeout. Externally published reference
follow/gesture/arm command topics in the same ROS domain also block gestures.
Programs outside this Hub/domain must still be stopped by the operator.

Gesture movement does not perform obstacle avoidance. Keep the robot remote
available. A zero request/accepted velocity is not confirmation that the robot
has physically stopped. Existing SDK command horizons (1 second), RPC timeout
and firmware behavior still determine physical response time.

## Jetson Orin Nano with ROS2 Foxy

Robot Hub can use the existing JetPack 5 Python 3.8 backend environment.
Set `R1_ROS_PREFIX=/opt/ros/foxy` for the camera processes. The RealSense 4.51
launch file uses a separate set of profile arguments that Hub detects at startup.
For the tested Orin profile set `R1_ROS_RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
With local discovery enabled the ROS participants use loopback in domain 42.

In RGB + Depth mode the Foxy driver requests 424×240 RGB and 480×270 raw
depth at 15 FPS or 30 FPS, aligns depth to RGB, and omits infrared and point cloud to
reduce processing load. RGB-only mode requests 640×480 at 30 FPS. Allow
several seconds for the USB reset and the first fresh frame after starting.

Set `R1_GESTURE_PYTHON` to the separate Python 3.8 ARM64 environment using
MediaPipe 0.10.9 and `R1_GESTURE_MODEL` to the gesture model. Set
`R1_SERVE_FRONTEND=true` to serve an existing `frontend/dist` build on the
same port as the API.

## Streams

The official `realsense2_camera` driver owns the USB device and publishes the
streams supported by D415, with color, depth, infrared1/2, depth alignment,
point cloud and TF enabled. System Services offers RGB + Depth at 15 FPS (`rgb_depth`) or 30 FPS over USB 3 (`rgb_depth_30`), and Hand Control RGB-only at 30 FPS (`hand_rgb`). The configured sensor rate can be higher than the rate of fresh RGB/depth pairs delivered to the Hub. RGB-only disables depth, infrared, synchronization, alignment and point cloud. Obstacle avoidance and marker following are blocked without depth. Stop consumers and the camera before changing profiles. Actual delivered/inference FPS depends on hardware and exposure. D415 has no
IMU, so no synthetic accelerometer/gyro data is generated. Metadata/extrinsics
are the driver's own outputs, depending on its installed version.

| Topics | ROS message |
| --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/Image`, native RGB |
| `/camera/depth/image_rect_raw` | `sensor_msgs/Image`, raw depth |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image`, depth aligned to RGB |
| `/camera/infra1/image_rect_raw`, `/camera/infra2/image_rect_raw` | `sensor_msgs/Image` |
| Corresponding `/camera_info` topics | `sensor_msgs/CameraInfo` |
| `/camera/depth/color/points` | `sensor_msgs/PointCloud2` |
| `/camera/{color,depth,infra1,infra2}/metadata` | Driver metadata |
| `/camera/extrinsics/depth_to_color`, `/tf`, `/tf_static` | Driver extrinsics and transforms |
| `/hand_gesture/result` | `std_msgs/String`, JSON with original image header, hands, scores and landmarks |
| `/hand_gesture/image` | `sensor_msgs/Image`, annotated RGB |

The UI topic details show graph publisher counts; a publisher count is not a
frame-rate/freshness guarantee. The **RGB live** indicator uses actual fresh
images. Frame freshness is published separately from the slower ROS graph snapshot
to prevent alternating Live/Waiting labels while frames are arriving. Stopped
frames still expire at the existing freshness threshold. Console uses native RGB without substituting the aligned depth image.
Autonomous Walk requires matching, fresh aligned depth/CameraInfo and keeps the
original source age when calculating corridor clearance. Missing depth stops
walking while native RGB preview can continue.

In RGB + Depth mode, enabled streams remain available over ROS2 while the camera node is on, even with
only Console open. RGB-only mode intentionally provides no depth data. This deliberately replaces the previous color-only USB
reconfiguration scheme. Only consumers requiring metric depth project XYZ in
the backend. Point cloud/infrared/metadata stay on ROS2 rather than being copied
through the web backend.

## Environment and dependencies

ROS and MediaPipe run in separate subprocesses using their own Python. The
existing backend interpreter, CUDA stack and Unitree DDS participant do not load
`rclpy` or MediaPipe. ROS image subscriptions use BestEffort + KeepLast(1);
the shared preview bridge is paced at 20 Hz and the independent hand recognizer processes at most 30 Hz. Atomic local files retain one newest RGB/depth
bundle and gesture result, using `/dev/shm` when available to avoid continuous
camera writes to Jetson storage; there is no frame queue or Python pickle transport.
Processes/readers are reused across page visits and closed during shutdown.

Install a ROS2 distribution appropriate for the host OS, with `realsense2_camera`,
`rclpy`, `sensor_msgs`, `std_msgs`, `cv_bridge`, NumPy and OpenCV. On this host
Jazzy and the reference MediaPipe environment already exist. JetPack 5's backend
Python 3.8 can communicate with a separate supported ROS Python, but the ROS
driver and RealSense USB support must also be installed on that host.

| Environment variable | Default |
| --- | --- |
| `R1_ROS_PREFIX` | `/opt/ros/${ROS_DISTRO:-jazzy}` |
| `R1_ROS_PYTHON` | `/usr/bin/python3` (must match the ROS distribution's ABI) |
| `R1_CAMERA_ROS_DOMAIN_ID` | `42`, separate from Unitree domain 0 |
| `ROS_LOCALHOST_ONLY` | `1` when unset; set `0` for remote ROS consumers |
| `R1_D415_SERIAL` | Unset; optionally select a device |
| `R1_ROS_REFERENCE` | `/home/daikai/r1-autonav-project/v2` |
| `R1_ROS_IPC_DIR` | `/dev/shm` when writable, otherwise the system temp directory |
| `R1_GESTURE_PYTHON` | `${R1_ROS_REFERENCE}/.venv-gesture/bin/python` |
| `R1_GESTURE_MODEL` | `${R1_ROS_REFERENCE}/models/gesture_recognizer.task` |

The MediaPipe Python must also import the installed `rclpy`/`cv_bridge`; use the
same Python minor version as ROS. To prepare the reference environment use its
`setup_gesture.py`; alternatively set the Python/model paths to an independently
prepared environment and MediaPipe canned-gesture `.task` model. No executable
code is loaded from the reference project's controller scripts.

For an already running ROS2 camera, select **Use an existing ROS2 camera
publisher** before starting. Match topic names, domain and discovery settings;
enable depth, alignment and calibration on that publisher. The reference
`start_camera.py` alone only enables color. Hub stops only its bridge and owned
processes, never an external camera publisher.

For ROS CLI inspection use the same domain/discovery settings:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 topic list
ros2 topic hz /camera/color/image_raw
```

## API

- `GET /api/robot/ros2/status`, `WS /api/robot/ros2/ws`: node/topic/gesture/motion status.
- `POST /api/robot/ros2/start`: `{"external_camera": false, "profile": "rgb_depth"}` (or `"hand_rgb"`); `/stop` shuts down owned nodes.
- `POST /api/robot/ros2/gesture/start`, `/stop`: recognition only.
- `GET /api/robot/ros2/gesture/feed`: annotated MJPEG preview.
- `POST /api/robot/gesture-control/start`: `{"dry_run": true, "linear_speed": 0.2, "turn_speed": 0.4}`.
- `POST /api/robot/gesture-control/heartbeat`: session's `lease_token` from start; send every 0.5 s.
- `POST /api/robot/gesture-control/stop`: request cancellation; `running` remains true until cleanup finishes.

Read-only endpoints never initialize a camera, recognition model or robot client.

## Validation

```bash
python3 -m unittest discover -s tests
cd frontend && npm run build
```

Native ROS2 check in an isolated domain, using synthetic RGB/depth and optionally
the real MediaPipe model, with **no USB access or robot SDK commands**:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91 R1_CAMERA_ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 tests/check_ros2_transport.py --recognition
```

The smoke check performs repeated fresh-frame reads across two start/stop cycles,
checks metric depth projection, stops synthetic depth while RGB continues, and
checks stale RGB/depth rejection. Hardware validation remains separate: measure
actual RGB/depth/infrared/point-cloud rates, USB load, mounting/clearance accuracy,
and sustained read-only FSM latency with camera/recognition active, following
[DDS_RESPONSIVENESS.md](DDS_RESPONSIVENESS.md). Automated tests never move the robot.

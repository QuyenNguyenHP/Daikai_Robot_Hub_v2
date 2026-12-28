# RealSense camera over ROS2

The ROS camera publishes once; Console, Teleoperation and Robot Navigation
consume those topics. RealSense is the default camera source. The optional
robot stereo/RTP source remains selectable; `R1_CAMERA_SOURCE=stereo` restores
that startup default. The `d415` API source identifier means ROS2 RealSense,
and never opens `pyrealsense2` in the web backend.

## Start from the UI

1. Open **System Services → RealSense · ROS2**, then press **Start ROS2 camera**.
   Robot Navigation can also start it, with RGB + Depth.
2. Wait for **RGB live**. Stop the views that use the camera, and navigation,
   before stopping it in System Services.

Robot Navigation needs RGB + Depth. How it uses the depth is described in
[LIDAR_ROS2.md](LIDAR_ROS2.md#d415-obstacles).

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

Set
`R1_SERVE_FRONTEND=true` to serve an existing `frontend/dist` build on the
same port as the API.

## Streams

The official `realsense2_camera` driver owns the USB device and publishes the
streams supported by D415, with color, depth, infrared1/2, depth alignment,
point cloud and TF enabled. System Services offers RGB + Depth at 15 FPS (`rgb_depth`) or 30 FPS over USB 3 (`rgb_depth_30`), and RGB only at 30 FPS (`hand_rgb`). The configured sensor rate can be higher than the rate of fresh RGB/depth pairs delivered to the Hub. RGB-only disables depth, infrared, synchronization, alignment and point cloud. Navigation is blocked without depth. Stop consumers and the camera before changing profiles. Actual delivered/inference FPS depends on hardware and exposure. D415 has no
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

The UI topic details show graph publisher counts; a publisher count is not a
frame-rate/freshness guarantee. The **RGB live** indicator uses actual fresh
images. Frame freshness is published separately from the slower ROS graph snapshot
to prevent alternating Live/Waiting labels while frames are arriving. Stopped
frames still expire at the existing freshness threshold. Console uses native RGB without substituting the aligned depth image.
Navigation requires fresh aligned depth with matching CameraInfo and keeps the
original source age. Missing depth stops the robot while the RGB preview can
continue.

In RGB + Depth mode, enabled streams remain available over ROS2 while the camera node is on, even with
only Console open. RGB-only mode intentionally provides no depth data. This deliberately replaces the previous color-only USB
reconfiguration scheme. Only consumers requiring metric depth project XYZ in
the backend. Point cloud/infrared/metadata stay on ROS2 rather than being copied
through the web backend.

## Environment and dependencies

ROS runs in separate subprocesses using its own Python. The
existing backend interpreter, CUDA stack and Unitree DDS participant do not load
`rclpy`. ROS image subscriptions use BestEffort + KeepLast(1);
the shared preview bridge is paced at 20 Hz. Atomic local files retain one newest RGB/depth
bundle, using `/dev/shm` when available to avoid continuous
camera writes to Jetson storage; there is no frame queue or Python pickle transport.
Processes/readers are reused across page visits and closed during shutdown.

Install a ROS2 distribution appropriate for the host OS, with `realsense2_camera`,
`rclpy`, `sensor_msgs`, `std_msgs`, `cv_bridge`, NumPy and OpenCV. On this host
Jazzy already exists. JetPack 5's backend
Python 3.8 can communicate with a separate supported ROS Python, but the ROS
driver and RealSense USB support must also be installed on that host.

| Environment variable | Default |
| --- | --- |
| `R1_ROS_PREFIX` | `/opt/ros/${ROS_DISTRO:-jazzy}` |
| `R1_ROS_PYTHON` | `/usr/bin/python3` (must match the ROS distribution's ABI) |
| `R1_CAMERA_ROS_DOMAIN_ID` | `42`, separate from Unitree domain 0 |
| `ROS_LOCALHOST_ONLY` | `1` when unset; set `0` for remote ROS consumers |
| `R1_D415_SERIAL` | Unset; optionally select a device |
| `R1_ROS_IPC_DIR` | `/dev/shm` when writable, otherwise the system temp directory |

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

- `GET /api/robot/ros2/status`, `WS /api/robot/ros2/ws`: node and topic status.
- `POST /api/robot/ros2/start`: `{"external_camera": false, "profile": "rgb_depth"}` (or `"hand_rgb"`); `/stop` shuts down owned nodes.

Read-only endpoints never initialize a camera or robot client.

## Validation

```bash
python3 -m unittest discover -s tests
cd frontend && npm run build
```

Native ROS2 check in an isolated domain, using synthetic RGB/depth, with **no USB access or robot SDK commands**:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91 R1_CAMERA_ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 tests/check_ros2_transport.py
```

The smoke check performs repeated fresh-frame reads across two start/stop cycles,
checks metric depth projection, stops synthetic depth while RGB continues, and
checks stale RGB/depth rejection. Hardware validation remains separate: measure
actual RGB/depth/infrared/point-cloud rates, USB load, mounting/clearance accuracy,
and sustained read-only FSM latency with camera/recognition active, following
[DDS_RESPONSIVENESS.md](DDS_RESPONSIVENESS.md). Automated tests never move the robot.

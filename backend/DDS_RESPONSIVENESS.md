# Jetson DDS responsiveness: RPC timeout 3104

Incident recorded: 2026-12-01 (Asia/Singapore).

## Meaning and observed symptoms

The installed Unitree SDK defines `3104` as `RPC_ERR_CLIENT_API_TIMEOUT`: no matching response arrived before the client's timeout. It does not prove that firmware rejected a command. For a write request, the command outcome may be unknown; do not automatically resend it.

Observed symptoms included:

- Moving commands becoming slow after the backend had run for a while, including after Distance Monitor was stopped.
- `FSM mode query failed with code 3104.`
- `Another robot control command is running.` while a request held the shared command lock waiting for RPC.
- HTTP health checks remaining responsive while a movement request spent about 3,001 ms in its FSM check.
- High CPU on the DDS `recvMC` thread and a backlog on the multicast receive socket.

Distance Monitor was initially suspected. Read-only reproduction also produced timeouts with the camera off; camera activity alone was not established as the root cause.

## Identified contributor and comparative evidence

Development's handover setup created ordinary Python `ChannelSubscriber` callbacks on `rt/lowstate` and `rt/lowcmd`. `LowState` may arrive near 1,000 Hz. Deserializing every sample and invoking Python callbacks in the shared DDS participant can consume receive-thread/GIL capacity needed for RPC responses. Those subscriptions remained active after leaving the page.

The IMU path already used native latest-sample retention to avoid this work. Development was changed to use the same `LatestTelemetrySubscriber` mechanism.

Read-only comparisons on the Jetson, with the full service setup and no movement commands:

| Setup | Read checks | RPC timeout failures |
| --- | ---: | ---: |
| Per-packet Development observers | 105 | 7 |
| Latest-sample Development observers | 105 | 0 |

After initialization, sampled batches for the revised setup typically took approximately 10–23 ms. Initialization itself took several seconds. This is evidence that the observers contributed to the problem, not proof that every `3104` has this cause or that all long-duration operating conditions are verified. Physical movement latency was not measured by these read-only checks.

## Required implementation pattern

Relevant files:

- [infrastructure/dds/telemetry_subscriber.py](infrastructure/dds/telemetry_subscriber.py): native DDS `History.KeepLast(1)` / `Reliability.BestEffort`, read from a polling thread.
- [shared/telemetry/imu.py](shared/telemetry/imu.py): latest-sample telemetry at 20 Hz.
- [features/development/service.py](features/development/service.py): latest-sample LowState/LowCmd handover observers at 20 Hz; reader cleanup during shutdown.
- [shared/control/service.py](shared/control/service.py): separate status-read and command RPC clients; background polling does not hold the movement lock; read-only action discovery has its own lock.

For backend monitoring, retain only the newest sample in native DDS and poll at `interval=0.05`. Throttling a Python callback after every sample has already been deserialized does not provide the same protection. These rules concern backend monitoring, not the real-time C++ robot controller.

Timestamp a handover observation when it is actually observed. With latest-sample polling, delayed LowCmd observation conservatively extends the required quiet interval. Keep the existing freshness windows, continuous quiet interval, and Passive acknowledgment before stopping the owned controller.

Keep subscriptions bounded in number and close them on shutdown. Restarting the backend is required after updating this implementation: replacing source files does not remove the old process's live DDS readers.

## Regression checks

The ROS2 RealSense path (`shared/camera/ros2_camera.py`, `shared/camera/ros2_worker.py`) runs ROS
in separate subprocesses and defaults to ROS domain 42. It must not initialize
ROS in the shared Unitree process. ROS sensor readers use BestEffort/KeepLast(1),
and conversion polls the newest image at 20 Hz for 15 FPS camera profiles or
30 Hz for 30 FPS profiles. Perception/graph/status reads never
hold a robot movement lock. Camera source timestamps must survive
the local IPC boundary. Read-only status endpoints must not start nodes.

Additional hardware-free tests are `test_ros2_camera.py`, `test_stream_velocity.py`
and `test_ros2_api.py`. See [ROS2.md](ROS2.md) for the native ROS synthetic-camera
check. Synthetic transport/model success does not establish USB performance or
sustained Unitree responsiveness on Jetson; repeat the hardware read-only checks
below with the camera and navigation active before physical use.

The ROS2 lidar path (`features/lidar_slam/service.py`, `features/lidar_slam/worker.py`) runs sllidar, rf2o,
slam_toolbox and Nav2 in separate subprocesses in the camera's local ROS domain.
The lidar gate called inside `stream_velocity` only reads the newest scan file and
takes a short lock of its own, never the lidar lifecycle lock, and never an RPC.
Navigation reuses `stream_velocity` and never retries a goal or velocity after an
unknown outcome. The D415 obstacle worker
(`features/robot_navigation/depth_worker.py`) is one more ROS subprocess, also while mapping, with
BestEffort/KeepLast(1) image readers at 15 Hz; the gate reads its newest file only.
The lidar odometry takes the robot heading from the existing 20 Hz IMU reader
(`Ros2LidarService.record_imu`), which only writes a small file and takes no lock.
Hardware-free tests: `test_lidar_navigation.py`, `test_depth_obstacles.py`,
`test_depth_monitor.py`, `test_low_obstacles.py`; see
[LIDAR_ROS2.md](LIDAR_ROS2.md).

Run from the repository root. Tests use mocked clients and do not move the robot:

```bash
python3 -m unittest discover -s tests -p test_development_telemetry.py
python3 -m unittest discover -s tests -p test_telemetry_subscriber.py
python3 -m unittest discover -s tests -p test_robot_development.py
python3 -m unittest discover -s tests -p test_control_poll_priority.py
python3 -m unittest discover -s tests -p test_robot_read_isolation.py
python3 -m unittest discover -s tests -p test_stop_responsiveness.py
```

For hardware validation, repeat read-only FSM/status queries over time with Development observers active. Compare timeout counts and latency before/after, examine receive-thread CPU and UDP backlog, and check repeated camera start/stop when the camera is available. A short clean run is not a guarantee of long-term stability.

If `3104` persists, record whether time was spent in the FSM check or velocity RPC using `last_command_timing_ms`, inspect logs, and investigate DDS/network/firmware responses. Do not assume camera load or subscriber rate is the explanation without new evidence. Obtain native thread stacks only while the robot is stopped and supported, since attaching a debugger temporarily pauses the backend.

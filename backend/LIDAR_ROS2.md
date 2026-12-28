# Lidar, SLAM and navigation over ROS2 (Foxy)

An RPLIDAR A2M12 on the robot's head (CP2102 USB serial, 256000 baud, 10 Hz,
about 1,900 points per scan, 16 m range) supplies the safety gate and SLAM on
the **Lidar & SLAM** page and, together with the D415, auto navigation on the
**Robot Navigation** page:

1. **Safety gate.** While the lidar runs, autonomous movement cannot go into a
   blocked corridor (front, rear, left or right).
2. **SLAM.** `slam_toolbox` builds a map and the map is saved. The robot
   publishes no odometry, so `rf2o_laser_odometry` estimates it from the laser.
3. **Auto navigation.** Nav2 (`map_server`, `amcl`, planner, controller and
   `bt_navigator`) drives to a goal picked on the map, around obstacles seen by
   the lidar or the D415.

## Processes

ROS2 runs in subprocesses with `/opt/ros/foxy` plus the lidar colcon workspace
(`~/ros2_lidar_ws/install`), through `ros_environment(overlays=...)`. They use
the same local domain as the RealSense camera (`R1_CAMERA_ROS_DOMAIN_ID`,
default 42, localhost only). The Unitree backend process does not import
`rclpy`.

| Process | Started by | Content |
| --- | --- | --- |
| `driver` | Start lidar | [lidar.launch.py](features/lidar_slam/launch/lidar.launch.py): `sllidar_node` → `/scan`, static TF `base_link → laser`, `rf2o_laser_odometry` (`/scan_filtered` → `/odom_rf2o`) |
| `worker` | Start lidar | [features/lidar_slam/worker.py](features/lidar_slam/worker.py): `/scan` → `/scan_filtered` (self-filter), scan/pose/map/plan/cmd_vel to `/dev/shm`, requests from the backend |
| `slam` | Start mapping | [mapping.launch.py](features/lidar_slam/launch/mapping.launch.py): `slam_toolbox` online async (`map → odom`, `/map`) |
| `slam` | Load map | [navigation.launch.py](features/lidar_slam/launch/navigation.launch.py): `map_server` (clean map, `/map`) + `amcl` (`map → odom`), `nav_map_server` (map with keep-out zones, `/nav_map`, read by the global costmap), `controller_server` (Regulated Pure Pursuit), `planner_server` (NavFn), `recoveries_server` (Wait only), `bt_navigator`, lifecycle managers |
| `depth` | Start mapping, Load map | [depth_worker.py](features/robot_navigation/depth_worker.py): aligned D415 depth → `/depth_scan` for the costmaps, obstacles and picture to `/dev/shm`; while mapping also the recorded low obstacles |

**Odometry.** rf2o's heading lags in a fast turn and it reports a movement that did
not happen: in the trace of 2026-12-28 the map pose moved about 0.6 m while the
robot turned on the spot. The worker therefore combines it with the robot IMU
([imu_odometry.py](features/lidar_slam/imu_odometry.py)) and publishes `/odom` and
`odom → base_link`: heading from the IMU, distance from rf2o. The position is held
while a navigation session has commanded no translation for 0.7 s. The backend
writes the IMU headings it already reads at 20 Hz to `imu.json`; there is no
extra DDS reader. Without IMU samples rf2o is used alone and the page says so
(`odometry` in the status: `imu` or `lidar`).

**Self-filter.** The worker sets returns inside the robot box to infinity
before SLAM, amcl and the costmaps see the scan. The default box is the gate
footprint plus 3 cm (front 0.23 m, rear 0.23 m, half width 0.33 m). Set
`R1_LIDAR_SELF_BOX=front,rear,half_width` if the arms or hands reach further.
The page shows how many returns per scan were removed.

The worker never sends robot commands. It only reports `/cmd_vel`. The backend
sends requests through files in `requests/` and waits for an answer in
`acks/`. These requests are goal (`NavigateToPose` action), drawn path (`FollowPath`
action), cancel, initial
pose (`/initialpose`), save map, reload the planner map (`nav_map_server`
`load_map`, after keep-out zones change) and reset. If no answer comes in time, the
outcome is reported as unknown and nothing is retried.

The saved maps are written by the worker from `/map` in the `map_server`
format (PGM + YAML) to `data/maps/`. `nav2_map_server` loads them. Maps are
site data saved on the robot, so they are not tracked in git.

**Node crashes.** If a node of the SLAM/Nav2 launch dies with an abnormal exit
code, for example amcl with -11 (segfault), the page shows the error, the
navigation session ends and the goal is cancelled. Press Load map again.
The launch may write a core file (up to 1 GiB, at the kernel `core_pattern`,
`/tmp/core.%e.%p` on the Orin), for a backtrace:
`gdb /opt/ros/foxy/lib/nav2_amcl/amcl /tmp/core.amcl.<pid> -batch -ex bt`.
On 2026-12-24, amcl segfaulted several times, each soon after in-place turns
at 0.9 rad/s started. The core dump showed the crash in
`AmclNode::uniformPoseGenerator`, called from `pf_update_resample`. That is
amcl's recovery (random particle injection), which runs when the scan fit drops
(fast turns blur the head-height scan). Recovery is therefore off
(`recovery_alpha_fast/slow: 0.0`); use Auto localize to re-localize.

**Behaviour tree.** [navigate_no_spin.xml](features/lidar_slam/launch/config/navigate_no_spin.xml)
replans at 1 Hz. Its recovery only clears costmaps and waits. There is no
autonomous Spin or BackUp. After 4 failed recoveries, or 70 s without
progress, the goal ends as ABORTED.

## Safety gate (autonomous only)

`RobotControlService.stream_velocity` applies `Ros2LidarService.autonomous_gate`.
Only Navigation uses `stream_velocity`. Console
buttons and Teleoperation do not pass through the gate.

- **Armed** from **Start lidar** until **Stop lidar**. While armed, a scan older
  than 0.35 s, a dead driver or a dead worker gives a zero command. It does not
  pass the command through. The lidar cannot be stopped while an autonomous
  session runs.
- Corridors are measured from the robot footprint in `base_link`. A direction
  is blocked when at least `min_points` returns lie inside it. Points inside
  the footprint are ignored.
- A blocked direction zeroes only the matching velocity component. `vx > 0` is
  stopped by the front corridor, `vx < 0` by the rear, and `vy` by left or
  right. Turning stays allowed. The gate can only reduce or zero a component.
  A larger or reversed result, or an exception, ends the stream with a zero
  command.
- The default distances are front 0.2 m for the lidar and 0.5 m for the D415,
  rear 0.4 m and side 0.3 m, with a
  0.05 m margin and a 0.40 × 0.60 m footprint. They can be changed on the page
  and are kept until the backend restarts.

- **Body width in front.** Only an obstacle in the width of the body (0.60 m) stops
  `vx > 0`. One in the 5 cm margin beside it only slows the robot down, so it can pass a
  gap slightly wider than itself. In such a gap 2-3 cm are free on each side, less
  than the D415 error and the sway of the robot: an arm can touch. Use a keep-out zone
  where that must not happen.
- **Slow near an obstacle.** With an obstacle within 0.5 m in front, margin included,
  the robot drives at 0.2 m/s at most, because it goes on for about 0.7 s after a
  stop: an estimated 7-14 cm at 0.2 m/s, 15-28 cm at 0.4 m/s.
- **Keep-out zones** (see below) are checked in the same gate, while navigating
  on a map that has them, even with the lidar corridors disabled. Without a
  map pose younger than 1 s, `vx`/`vy` are zeroed.

**Limit:** the scan plane is at head height. Tables, chairs, steps, boxes and
people sitting on the floor below that plane are **not** seen by the lidar. The
D415 covers them ahead of the robot only. Keep the remote stop ready.

## D415 obstacles

The D415 sits on the head and looks ahead and down. While mapping or with a map loaded,
[depth_worker.py](features/robot_navigation/depth_worker.py) processes the newest
aligned depth image at 10 Hz ([depth_obstacles.py](features/robot_navigation/depth_obstacles.py)):

1. **Floor.** The calibration gives camera height and tilt. Each frame is adjusted
   to the floor it sees (at most 6° and 8 cm), because the robot sways.
2. **Obstacles** are points more than 10 cm (14.5 cm at 3 m) above the floor and
   below 1.5 m, within 3 m, with at least 4 points in a 5 cm cell.
3. **Memory.** A low obstacle leaves the picture before the robot reaches it. Its
   cells are kept in `odom` until the camera sees floor there again, or for 15 s
   (30 s within 1 m of the robot). Frames taken in a turn faster than 0.5 rad/s do
   not change the memory, which would smear obstacles; the gate still uses them.
4. **Output.** `/depth_scan` feeds a `depth_layer` in both costmaps. It is separate
   from the lidar layer, whose rays pass above low obstacles and would clear them.

The page shows the RGB picture beside the map, with the front corridor of the gate:
red obstacles are in it and stop the robot, orange ones are in the margin and slow it
down, yellow ones are only planned around. An arrow marks the side of an obstacle that
stops or slows the robot, also when it is remembered below the camera view; the white line is the stop distance.

**Free floor ahead.** Driving ahead also needs floor in at least 70% of the 5 cm
cells of the front corridor, from the nearest floor in the picture to the stop
line (at least 20 cm). After three frames in a row without it (0.3 s) the page shows "no free
floor ahead" and the robot can only turn. This also stops it at steps down, and at
shiny or black floor without depth.

The Hub gate applies the same corridors to these obstacles, with a front stop of its
own (0.5 m), because closer low obstacles are below the picture. It
sends a zero command when the depth is older than 0.6 s, the floor is not
calibrated, or there is no odometry. When less than 10% of the picture has depth
(covered, or against a wall) only turning is allowed.

**Calibrate floor** needs the robot standing still in front of about 2 m of clear,
flat floor. Repeat it when the camera or head moves. The camera is assumed to face
straight ahead. **Camera ahead of robot centre** is entered by hand; 0 makes
obstacles look closer than they are, which is the safe side. A tilt of about 30°
shows the floor from about 1 m ahead; a level camera would only see it from more
than 3 m, too late for low obstacles.

**Limits:** nothing beside or behind the robot, glass, mirrors and shiny or black
surfaces, steps down, objects lower than about 10-15 cm, and new obstacles that
appear closer than the visible floor.

## Low obstacles in the map

A saved map has two layers. The lidar makes the walls (`NAME.pgm`). While it does,
the D415 records tables, chairs and boxes below the lidar plane, saved beside it as
`NAME.low.pgm` (same size, 0 = obstacle). Logic:
[low_obstacles.py](features/robot_navigation/low_obstacles.py).

- **Recording** starts with **Start mapping** and needs the D415 (RGB + Depth) and a
  calibrated floor. Without them mapping goes on with the lidar alone, and the page
  says that low obstacles are not recorded. Frames count only within 2.5 m, with the floor in
  the picture and when the robot turns slower than 0.5 rad/s.
- **Seen several times.** Each frame adds 1 to a 5 cm cell with an obstacle and takes
  1 from a cell with floor. A cell is kept from 8 points on, seen over at least
  1.5 s. People walking past are mostly left out; a person who stood still stays until
  the camera sees that floor again.
- **Save map** stores both layers. Cells within 20 cm of a lidar wall are dropped, so
  walls do not get thicker. Saving again under the same name replaces both layers.
- **Use.** Load map paints the layer as wall in the planner copy (`/nav_map`), and
  drawn paths are checked against it. A goal on a recorded obstacle is refused.
  amcl and Auto localize keep the walls only, because the lidar cannot see low obstacles.
  The Hub gate does not use the layer; it stops for what the sensors see now.
- **Moved furniture.** A recorded obstacle stays in the planner map even when the
  camera sees it is gone. Erase it with **Erase low obstacle** in the map editor and
  save (`PUT /maps/{name}/low-obstacles`); on the active map this applies at once.
- **Accuracy.** Positions are placed with the SLAM pose of the moment. If slam_toolbox
  corrects the map later (loop closure), cells recorded before do not move with it;
  walk past them again: floor seen at the old place removes them. Expect errors of
  10-15 cm, so a narrow gap can look closed. The limits of the D415 above apply.

## Map editor and keep-out zones

The **Map editor & keep-out zones** panel on the Lidar page opens a saved map
(`GET /api/robot/lidar/maps/{name}`).

- **Cleanup.** Brushes paint cells free (remove ghost rays and people), wall
  (close gaps and doorways) or unknown, with undo. The result is saved only as
  a **new** map (`POST /maps/{name}/save-as`). An existing name is refused and
  the source map is never changed. Low obstacles and zones are copied with it.
- **Keep-out zones** are axis-aligned rectangles in the map frame, stored next
  to the map as `NAME.zones.json` (`PUT /maps/{name}/zones`, at most 50, each
  at least 5 cm per side). Logic: [features/lidar_slam/keepout.py](features/lidar_slam/keepout.py).
  - **Nav2.** Load map writes a planner copy of the map with each zone
    grown by the larger body half-size plus 0.10 m and painted as wall. It is
    served by `nav_map_server` on `/nav_map`, which the global costmap reads,
    so paths go around the zones. amcl keeps the clean `/map`, because the
    lidar cannot see a zone. Saving zones on the active map reloads the
    planner copy through `load_map`.
  - **Hub gate.** On the active navigation map, Navigation cannot
    move into a zone. The command is projected 1 s ahead (at
    least 0.3 m) with a 0.10 m margin. If the footprint would go deeper into a
    zone, `vx`/`vy` are zeroed. Turning, and moving out of a zone, stay
    allowed. New zones apply at once.
  - Goals whose footprint touches a zone are refused.
  - Zones are only as good as the pose: localize before relying on them.
    They do not apply in Off or Mapping mode, where there is no map pose.
- **Delete** removes a map, its image, its low obstacles and its zones. The map in use for
  navigation cannot be deleted.

## Navigation session

`RobotNavigationService` forwards the newest `/cmd_vel` to `stream_velocity`
(`recheck_locomotion=True`, live FSM 811/816 every second) only while:

- the browser lease is renewed (heartbeat every 0.5 s, expires after 2 s,
  stopped when the page is hidden or left),
- `cmd_vel` is younger than 0.5 s (otherwise zero),
- the goal is active in Nav2 (SUCCEEDED, ABORTED or PREEMPTED ends the session),
- the session is younger than 10 minutes.

Velocity is clamped to the page limits (default 0.4 m/s and 1.0 rad/s, at most
0.5 m/s and 1.0 rad/s), with no lateral motion. When a
session ends without reaching the goal, the goal is cancelled. Start requires
navigation mode, a fresh scan, usable D415 depth, the gate enabled and a map pose
younger than 1 s. The D415 camera cannot be stopped during a session. Navigation,
Teleoperation, arm actions and the Development handover exclude one another; the
Console Stop button ends navigation.

Each session keeps a read-only trace at 5 Hz, until the next session starts:
Nav2's `cmd_vel`, the command within the page limits (`command`), the gate
result, the velocity last sent to the robot after the gate and acceleration
limit (`sent`), the Nav2 state, the map pose, the robot IMU yaw and yaw rate
(`imu`) and its tilt (`tilt`: roll, pitch in degrees, then their rates in rad/s).
It is read with
`GET /api/robot/navigation/trace`. If the IMU turns but the map pose does not,
localization lost track. If neither turns while a turn is commanded, the robot
did not follow the command.

Foxy's Regulated Pure Pursuit caps each command at the measured speed (rf2o
`/odom`) plus `max_linear_accel × 0.1 s`. The R1 does not step at very low
speeds, so a small acceleration leaves the measured speed at 0 and the command
stuck at its first step (0.05 m/s with 0.5 m/s²; around 0.25 m/s with 2.5 m/s²). The acceleration limits in
`config/nav2.yaml` are therefore high, and the minimum approach and turning
speeds are 0.4 m/s. The R1 also ignores small commands: in a trace, an in-place
turn at 0.5 rad/s left the IMU yaw rate near 0. Nav2 therefore drives at
0.4 m/s (also the minimum) and turns in place at 1.0 rad/s. The R1 locomotion
controller does the ramping.

**Drawn path.** **Draw path** takes up to 50 clicked points.
[drawn_path.py](features/lidar_slam/drawn_path.py) joins them from the robot's
pose in straight lines and rounds the corners where there is room. The path is
refused if it crosses a wall, keep-out zone or unmapped cell, passes closer than
the body needs to turn on the spot (0.41 m with the default footprint; relaxed
for the first 0.6 m if the robot already stands closer), or comes within 0.5 m
of itself. `POST /api/robot/navigation/path/check` previews it and sends nothing;
`path/start` checks again from the current pose. The worker sends the path to
Nav2's `FollowPath` action and watches the next 2.5 m for lidar or D415 points
that are not walls of the map. When one is within 0.45 m of the path, it asks
Nav2's planner for a way to the path behind the obstacle, and the robot follows
the drawn path again from there ([detour.py](features/robot_navigation/detour.py)).
Without a way around, or with an obstacle on the end of the path, the robot waits
and asks again every 2 s; the session ends after 60 s without progress. Nav2 fixes the
path end in `odom`, so the worker sends the same path again when localization
moves `map -> odom`. Lease, speed limits, gate, Stop and trace are the same as
for a goal.

**At an obstacle.** The gate zeroes `vx` when the front corridor is blocked, and
the R1 ignores the small `wz` of a curve. After 0.5 s the Hub therefore looks for
the smallest turn that frees the corridor (`lidar_gate.clear_heading`), prefers the
side to which the plan bends, turns by that angle measured with the IMU, stands
0.7 s and looks again. It turns at most 60°, or 25° when the plan goes straight
on. After four turns without progress it tries only every 8 s.

**Out of reach.** After 5 s without driving 0.15 m the page shows what blocks the
robot and counts down; after 60 s the session ends with "Cannot reach the goal".
An abort by Nav2 is reported the same way.

**Turns in place** go to the side Nav2 asks for. A new turn keeps its side for
0.8 s, because Nav2's sign flickers while the target is almost behind the robot.
The session ends with an error when the robot has turned one and a half times
without driving 0.3 m. Until 2026-12-28 the Hub always turned right; a small
correction to the left became almost a full turn, and at an obstacle the robot
kept spinning.

**Goal tolerance.** A goal is reached within 0.35 m and 0.2 rad (11°). The R1
coasts about 0.25 m after the forward command drops to 0. With a 0.25 m
tolerance it stopped on the boundary, and Nav2 alternated between turning to the
goal heading and turning back to the goal point (+0.9/-0.9 rad/s). Keep
`goal_checker.xy_goal_tolerance` and `FollowPath.goal_dist_tol` equal.

## Using it

1. **Start lidar**. In the local view, forward is up. Put an object in front
   of the robot and check that it appears above the blue footprint. If not,
   set `R1_LIDAR_YAW` and restart the backend. The default `1.5708` (+90°)
   matches the R1 head mount, where the lidar's 0° points to the robot's left;
   use `0` if it points forward and `3.14159` if it points backwards. With nothing near the robot, every
   direction should read CLEAR. Otherwise enlarge `R1_LIDAR_SELF_BOX` and the
   gate footprint.
2. Start the D415 on **Robot Navigation**, then **Start mapping** and, the first time,
   **Calibrate floor** there. Walk the robot slowly through the area with the
   Console or the remote, also towards the furniture from about 2.5 m. Then enter a name and press **Save map**.
3. On **Robot Navigation**, start the D415 and press **Load map**. The first time,
   press **Calibrate floor**. amcl starts at the map origin, which is where mapping
   began, facing the same way. The backend then localizes once on its own:
   as soon as amcl reports a pose (up to 60 s) it runs Auto localize. It
   does not retry; if the fit is poor it shows the reason. Goals are refused
   while this runs. If the red scan still does not match the walls, press
   **Auto localize** again (or **Set initial pose**: click, drag for
   heading). amcl cannot
   recover from a large heading error on its own; a wrong pose makes the scan
   look like obstacles across the room and the planner fails. Nav2 needs a few
   seconds to activate.
4. Put the robot in locomotion (FSM 811), **Pick goal** (press on the map and
   drag to point the arrow), adjust **Goal heading** if needed, then **Go to goal**.
   0° points right on the map and positive angles turn left.
   Or **Draw path**, click the points in order, then **Follow path**.
   **Stop navigation**, or leaving the page, stops the robot.

## Auto localize

It runs once after each reached goal and after **Stop navigation** (or leaving
the page), but not after an aborted goal, a lost connection or a fault: the
backend waits 2 s for the robot to settle, then localizes. New goals are refused
until it finishes, and the robot should not be moved meanwhile. A poor fit keeps
the current amcl pose and shows the reason.

It also runs once automatically after each **Load map** (pass
`auto_localize: false` to `/api/robot/lidar/mode` to skip it), and on demand
with the button. A mode change or Stop lidar while it waits cancels it, so a
pose found on one map is never applied to another. The state is in the
status as `localization` (`waiting`, `running`, `ok` or `failed`).

[features/lidar_slam/scan_matching.py](features/lidar_slam/scan_matching.py) finds the robot pose on the active map
from the newest scan. It builds a distance-to-wall field, then scores every
free position on a 0.2 m grid and every heading in 5° steps by the mean
distance of the scan points to walls. The best poses are refined to 0.05 m and
1°. The pose is sent to amcl as `/initialpose` only when:

- the mean distance is at most 10 cm and at least 70% of the points lie within
  10 cm of a wall (real maps carry ray noise, so a correct fit is often 4–7 cm),
- every clearly different pose (more than 0.6 m or 25° away) fits at least
  2 cm and 1.5 times worse.

Otherwise it refuses with the reason, for example in a symmetric room. The
search runs as a separate process (about 5 s on the Orin for a 22 × 13 m map),
not inside the Unitree backend process. It only sets the localization and
never moves the robot. It is refused while a navigation session runs.

## Configuration (environment, e.g. `/etc/default/daikai-robot-hub`)

| Variable | Default | |
| --- | --- | --- |
| `R1_LIDAR_SERIAL_PORT` | first `/dev/serial/by-id/*CP210*`, else `/dev/ttyUSB0` | lidar port |
| `R1_LIDAR_X`, `R1_LIDAR_Y`, `R1_LIDAR_Z` | `0`, `0`, `1.30` | lidar position in `base_link` (m) |
| `R1_LIDAR_YAW`, `R1_LIDAR_ROLL` | `1.5708`, `0` | mounting angles (rad); yaw +90° = lidar 0° points to the robot's left; roll `3.14159` = upside down |
| `R1_LIDAR_SELF_BOX` | `0.23,0.23,0.33` | robot box removed from the scan: front, rear, half width (m) |
| `R1_LIDAR_WS` | `~/ros2_lidar_ws` | colcon workspace (its `install` is overlaid) |
| `R1_MAPS_DIR` | `data/maps` | |
| `R1_D415_MOUNT` | `data/d415_mount.json` | D415 calibration, written by the page |
| `R1_ROS_PREFIX`, `R1_ROS_PYTHON`, `R1_ROS_RMW_IMPLEMENTATION`, `R1_CAMERA_ROS_DOMAIN_ID` | as for the camera | see [ROS2.md](ROS2.md) |

## Installing on the Orin (no sudo)

```bash
cd ~/Daikai_Robot_Hub_v2 && deploy/ros2/setup_lidar_ws.sh
```

This builds `sllidar_ros2`, `rf2o_laser_odometry` (with a Foxy header patch)
and `slam_toolbox` (`foxy-devel`) in `~/ros2_lidar_ws`. slam_toolbox is patched
to keep 10 scans waiting for the odom transform instead of 1: rf2o publishes
`odom → base_link` only after it has processed a scan, and with a queue of 1
most scans were dropped ("Message Filter dropping message … reason
'Unknown'"). Stop SLAM and navigation before rebuilding. The build takes about
half an hour with 2 compiler jobs. Nav2 and `tf2_ros` come from the installed
Foxy packages. The user must be in the `dialout` group for the serial port.

## Tests

```bash
python3 -m unittest discover -s tests -p test_lidar_navigation.py
python3 -m unittest discover -s tests -p test_keepout_maps.py
python3 -m unittest discover -s tests -p test_drawn_path.py
python3 -m unittest discover -s tests -p test_scan_matching.py
python3 -m unittest discover -s tests -p test_imu_odometry.py
python3 -m unittest discover -s tests -p test_depth_obstacles.py
python3 -m unittest discover -s tests -p test_depth_monitor.py
python3 -m unittest discover -s tests -p test_low_obstacles.py
```

These tests use files and mocks only, with no ROS and no robot motion. A
passing run does not establish behaviour on hardware. Before relying on the
gate, check with the robot standing still: put an obstacle in each corridor
and watch the indicators. Then repeat the read-only FSM checks in
[DDS_RESPONSIVENESS.md](DDS_RESPONSIVENESS.md) with the lidar, SLAM and camera
running.

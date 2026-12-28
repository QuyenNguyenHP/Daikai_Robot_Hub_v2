"""ROS2 bridge between the lidar/SLAM/Nav2 graph and the Hub.

Runs in the ROS Python (/usr/bin/python3 with Foxy and the lidar workspace),
never in the Unitree backend process. It never sends robot commands.

  /scan -> /scan_filtered   returns inside the robot footprint (head, arms,
                            body) are removed before SLAM, amcl and costmaps
  /odom_rf2o -> /odom, TF   laser odometry with the heading of the robot IMU
                            (imu.json, written by the backend)
  scan.json                 newest scan as base_link points, one per degree
  pose.json                 map -> base_link at 10 Hz
  map.png / map.json        newest /map at most once per second
  nav.json                  NavigateToPose state, plan and /cmd_vel
  requests/ -> acks/        goal, cancel, initial pose, save map, reload the
                            planner map (keep-out zones, low obstacles)
                            in nav_map_server

The backend decides, with its own gates, whether /cmd_vel reaches the robot.
"""
import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from PIL import Image
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros.buffer import Buffer
from tf2_ros.transform_broadcaster import TransformBroadcaster
from tf2_ros.transform_listener import TransformListener

from backend.features.lidar_slam.imu_odometry import ImuOdometry
from backend.features.lidar_slam.path_follower import PathFollower
from backend.features.robot_navigation import detour, low_obstacles
from backend.features.robot_navigation.depth_obstacles import transform

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
FILTERED_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS_NAMES = {GoalStatus.STATUS_UNKNOWN: 'UNKNOWN', GoalStatus.STATUS_ACCEPTED: 'PENDING',
                GoalStatus.STATUS_EXECUTING: 'ACTIVE', GoalStatus.STATUS_CANCELING: 'PREEMPTING',
                GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'PREEMPTED',
                GoalStatus.STATUS_ABORTED: 'ABORTED'}


# A drawn path is sent again when map -> odom moved this much since the last send,
# except near its end, where Nav2 is already settling on the goal.
PATH_UPDATE_M = 0.05
PATH_UPDATE_RAD = math.radians(2)
PATH_UPDATE_PERIOD_S = 1.0
PATH_UPDATE_END_M = 0.7
# Unexpected obstacles on a drawn path: how often to look, and to ask again after no way was found.
DETOUR_PERIOD_S = 0.5
DETOUR_RETRY_S = 2.0
DETOUR_TIMEOUT_S = 5.0
DETOUR_REACH_M = 3.5
OBSTACLE_MAX_AGE_S = 0.6


def atomic_write(path, data, binary=False):
    tmp = path.with_name('.%s.tmp' % path.name)
    with open(str(tmp), 'wb' if binary else 'w') as handle:
        handle.write(data)
    os.replace(str(tmp), str(path))


def atomic_json(path, payload):
    atomic_write(path, json.dumps(payload, separators=(',', ':')))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def grid_image(grid):
    """Occupancy values to a grayscale image, row 0 at the top (map y up)."""
    data = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
    image = np.full(data.shape, 205, dtype=np.uint8)          # unknown
    image[(data >= 0) & (data < 25)] = 254                     # free
    image[data >= 65] = 0                                      # occupied
    return np.flipud(image)


def write_map(grid, yaml_path):
    """Save in map_server format (trinary PGM + YAML), readable by nav2_map_server."""
    yaml_path = Path(yaml_path)
    image_path = yaml_path.with_suffix('.pgm')
    image = grid_image(grid)
    header = b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0])
    atomic_write(image_path, header + image.tobytes(), binary=True)
    origin = grid.info.origin
    text = ('image: %s\nmode: trinary\nresolution: %.6f\norigin: [%.6f, %.6f, %.6f]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n') % (
        image_path.name, grid.info.resolution, origin.position.x, origin.position.y,
        yaw_of(origin.orientation))
    atomic_write(yaml_path, text)


def self_filter_mask(ranges, angles, mount, box):
    """True for returns that land inside the robot box in base_link."""
    lx, ly, lyaw, flipped = mount
    front, rear, half = box
    a = (-angles if flipped else angles) + lyaw
    x = lx + ranges * np.cos(a)
    y = ly + ranges * np.sin(a)
    return (x <= front) & (x >= -rear) & (np.abs(y) <= half), x, y


class LidarBridge(Node):
    def __init__(self, directory, mount, box):
        super().__init__('robot_hub_lidar_bridge')
        self.directory = Path(directory)
        self.requests = self.directory / 'requests'
        self.acks = self.directory / 'acks'
        self.requests.mkdir(parents=True, exist_ok=True)
        self.acks.mkdir(parents=True, exist_ok=True)
        self.mount = mount
        self.box = box
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        self.odometry = ImuOdometry()
        self.grid = None
        self.grid_pending = False
        self.last_map_write = 0.0
        self.map_version = 0
        self.nav = {'state': 'IDLE', 'goal': None, 'plan': [], 'cmd_vel': None, 'status_text': '',
                    'detour': None}
        self.goal_handle = None
        self.goal_serial = 0
        self.follower = None            # drawn path in progress
        self.path_poses = []
        self.path_planned = []          # True for poses of a detour
        self.path_changed = False
        self.occupied = None            # walls of /map and recorded low obstacles as a boolean grid
        self.scan_points = (0.0, np.empty((0, 2)))
        self.next_detour = 0.0
        self.planning = None            # time of the open planner request
        self.path_sent = None           # (time, map -> odom) of the last send
        self.scan_count = 0
        self.rate_started = time.monotonic()
        self.scan_hz = 0.0

        self.filtered = self.create_publisher(LaserScan, '/scan_filtered', FILTERED_QOS)
        self.initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.path_client = ActionClient(self, FollowPath, 'follow_path')
        self.planner_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_map_loader = self.create_client(LoadMap, '/nav_map_server/load_map')
        self.create_subscription(LaserScan, '/scan', self.on_scan, SENSOR_QOS)
        self.odom = self.create_publisher(Odometry, '/odom', 5)
        self.create_subscription(Odometry, '/odom_rf2o', self.on_odometry, 5)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 1)
        self.create_subscription(NavPath, '/plan', self.on_plan, 1)
        self.create_timer(0.1, self.on_timer)

    # --- sensors -------------------------------------------------------------
    def on_scan(self, scan):
        received = time.monotonic()
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.05)) & (ranges <= scan.range_max)
        inside, x, y = self_filter_mask(np.where(valid, ranges, 0.0), angles, self.mount, self.box)
        keep = valid & ~inside
        filtered = LaserScan()
        filtered.header = scan.header
        for field in ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
                      'scan_time', 'range_min', 'range_max'):
            setattr(filtered, field, getattr(scan, field))
        filtered.ranges = np.where(keep, ranges, np.inf).astype(np.float32).tolist()
        filtered.intensities = list(scan.intensities)
        self.filtered.publish(filtered)

        x, y = x[keep], y[keep]
        # One nearest point per degree around base_link: small file, closest return kept.
        bins = np.degrees(np.arctan2(y, x)).round().astype(np.int32) % 360
        distance = np.hypot(x, y)
        order = np.lexsort((distance, bins))
        first = np.ones(order.size, dtype=bool)
        first[1:] = bins[order][1:] != bins[order][:-1]
        chosen = order[first]
        self.scan_points = (received, np.stack((x[chosen], y[chosen]), axis=1))
        self.scan_count += 1
        elapsed = received - self.rate_started
        if elapsed >= 2.0:
            self.scan_hz = self.scan_count / elapsed
            self.scan_count = 0
            self.rate_started = received
        atomic_json(self.directory / 'scan.json', {
            'received_at': received,
            'stamp': scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9,
            'raw_points': int(valid.sum()), 'self_points': int((valid & inside).sum()),
            'hz': round(self.scan_hz, 2),
            'points': np.round(np.stack((x[chosen], y[chosen]), axis=1), 3).tolist(),
        })

    def on_odometry(self, message):
        stamp = message.header.stamp
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        try:
            rows = json.loads((self.directory / 'imu.json').read_text())['rows']
        except (OSError, ValueError, KeyError, TypeError):
            rows = []                  # rf2o alone until the backend sends IMU samples
        laser = message.pose.pose
        pose = self.odometry.update(time.monotonic() - age,
                                    (laser.position.x, laser.position.y, yaw_of(laser.orientation)), rows)
        if pose is None:
            return
        x, y, yaw = pose
        message.header.frame_id, message.child_frame_id = 'odom', 'base_link'
        self.pose_message({'x': x, 'y': y, 'yaw': yaw}, laser)
        message.twist.twist.linear.x, message.twist.twist.angular.z = self.odometry.velocity
        self.odom.publish(message)
        moved = TransformStamped()
        moved.header, moved.child_frame_id = message.header, 'base_link'
        moved.transform.translation.x, moved.transform.translation.y = x, y
        moved.transform.rotation = laser.orientation
        self.broadcaster.sendTransform(moved)

    def on_map(self, grid):
        self.grid = grid
        self.grid_pending = True
        self.find_known()

    def find_known(self):
        grid = self.grid
        shape = (grid.info.height, grid.info.width)
        self.occupied = np.asarray(grid.data, dtype=np.int8).reshape(shape) >= 65
        try:                           # written by the backend for the map in use
            self.occupied |= np.flipud(low_obstacles.read_layer(self.directory / 'low.pgm', shape))
        except (OSError, ValueError) as exc:
            self.get_logger().error('Low obstacles are unreadable: %s' % exc)

    def on_cmd_vel(self, twist):
        self.nav['cmd_vel'] = {'vx': twist.linear.x, 'vy': twist.linear.y, 'wz': twist.angular.z,
                               'received_at': time.monotonic()}
        self.write_nav()

    def on_plan(self, path):
        poses = path.poses[::5] + path.poses[-1:]
        self.nav['plan'] = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in poses]
        self.write_nav()

    def nav_map_loaded(self, future):
        try:
            result = future.result().result
        except Exception as exc:  # reported in the log only; the Hub gate already has the zones
            self.get_logger().error('Planner map reload failed: %s' % exc)
            return
        if result != LoadMap.Response.RESULT_SUCCESS:
            self.get_logger().error('Planner map reload failed (result %d).' % result)
        else:
            self.get_logger().info('Planner map reloaded.')

    def write_nav(self):
        atomic_json(self.directory / 'nav.json', dict(self.nav, updated_at=time.monotonic()))

    # --- periodic --------------------------------------------------------------
    def on_timer(self):
        now = time.monotonic()
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
            t = transform.transform.translation
            stamp = Time.from_msg(transform.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            # The TF buffer keeps old transforms; only a fresh one is a pose.
            # amcl post-dates map -> odom by its transform tolerance (negative age).
            if not -1.0 <= age <= 1.0:
                raise LookupError('stale map -> base_link')
            atomic_json(self.directory / 'pose.json', {
                'x': round(t.x, 3), 'y': round(t.y, 3), 'yaw': round(yaw_of(transform.transform.rotation), 4),
                'tf_age_s': round(age, 3), 'updated_at': now})
        except Exception:      # no map -> base_link transform yet
            pass
        if self.grid_pending and now - self.last_map_write >= 1.0:
            grid = self.grid
            self.grid_pending = False
            self.last_map_write = now
            self.map_version += 1
            tmp = self.directory / '.map.png.tmp'
            Image.fromarray(grid_image(grid)).save(str(tmp), format='PNG')
            os.replace(str(tmp), str(self.directory / 'map.png'))
            origin = grid.info.origin
            atomic_json(self.directory / 'map.json', {
                'version': self.map_version, 'width': grid.info.width, 'height': grid.info.height,
                'resolution': grid.info.resolution, 'origin_x': origin.position.x,
                'origin_y': origin.position.y, 'origin_yaw': yaw_of(origin.orientation), 'updated_at': now})
        self.update_path(now)
        self.handle_requests()
        atomic_json(self.directory / 'worker.json', {'updated_at': now, 'pid': os.getpid(),
                                                       'odometry': self.odometry.source})

    # --- drawn path -------------------------------------------------------------
    def map_to_odom(self):
        transform = self.tf.lookup_transform('map', 'odom', Time()).transform
        return transform.translation.x, transform.translation.y, yaw_of(transform.rotation)

    def send_path(self):
        goal = FollowPath.Goal()
        goal.controller_id = 'FollowPath'
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in self.path_poses:
            pose = PoseStamped()
            pose.header = goal.path.header
            self.pose_message({'x': x, 'y': y, 'yaw': yaw}, pose.pose)
            goal.path.poses.append(pose)
        self.path_sent = (time.monotonic(), self.map_to_odom())
        return self.path_client.send_goal_async(goal)

    def path_report(self, follower, state, text):
        if follower is self.follower:
            self.nav.update(state=state, status_text=text)
            self.write_nav()

    def update_path(self, now):
        if self.follower is None or not self.follower.active or self.follower.handle is None:
            return
        self.look_for_detour(now)
        if self.path_changed:
            if self.follower.submit():
                self.path_changed = False
            return
        sent_at, old = self.path_sent
        if now - sent_at < PATH_UPDATE_PERIOD_S:
            return
        try:
            new = self.map_to_odom()
            robot = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        except Exception:      # no transform now; the controller has its own check
            return
        end = self.path_poses[-1]
        # Measured at the robot, so a rotation about a far-away origin is not overstated.
        def seen_from(transform, x, y):
            tx, ty, yaw = transform
            c, s = math.cos(yaw), math.sin(yaw)
            return c * (x - tx) + s * (y - ty), -s * (x - tx) + c * (y - ty)
        moved = math.dist(seen_from(new, robot.x, robot.y), seen_from(old, robot.x, robot.y))
        turned = abs(math.atan2(math.sin(new[2] - old[2]), math.cos(new[2] - old[2])))
        if (math.hypot(end[0] - robot.x, end[1] - robot.y) > PATH_UPDATE_END_M
                and (moved > PATH_UPDATE_M or turned > PATH_UPDATE_RAD)):
            self.follower.submit()

    def new_obstacles(self, now, robot):
        """Lidar and D415 points near the robot (map frame) that are neither mapped walls nor recorded low obstacles."""
        found = []
        at, points = self.scan_points
        if now - at <= OBSTACLE_MAX_AGE_S:
            found.append(points)
        try:
            depth = json.loads((self.directory / 'depth.json').read_text())
            if now - depth['captured_at'] <= OBSTACLE_MAX_AGE_S and depth.get('points'):
                found.append(np.asarray(depth['points'], dtype=float))
        except (OSError, ValueError, KeyError, TypeError):
            pass
        if not found or self.occupied is None:
            return []
        points = np.concatenate(found)
        points = points[np.hypot(points[:, 0], points[:, 1]) <= DETOUR_REACH_M]
        info = self.grid.info
        return detour.unexpected(transform(points, robot), self.occupied, info.resolution,
                                 (info.origin.position.x, info.origin.position.y))

    def set_detour(self, state):
        if self.nav.get('detour') != state:
            self.nav['detour'] = state
            self.write_nav()

    def look_for_detour(self, now):
        """Ask Nav2's planner for a way around an obstacle on the drawn path."""
        if self.planning is not None:
            if now - self.planning <= DETOUR_TIMEOUT_S:
                return
            self.planning = None
            self.next_detour = now + DETOUR_RETRY_S
        if now < self.next_detour:
            return
        self.next_detour = now + DETOUR_PERIOD_S
        try:
            found = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except Exception:      # no localization now
            return
        robot = (found.translation.x, found.translation.y, yaw_of(found.rotation))
        index = detour.check(self.path_poses, self.path_planned, robot, self.new_obstacles(now, robot))
        if index is None:
            self.set_detour('around' if any(self.path_planned) else None)
            return
        if index == 'end' or not self.planner_client.server_is_ready():
            self.set_detour('blocked')
            return
        x, y, yaw = self.path_poses[index]
        goal = ComputePathToPose.Goal()
        target = goal.pose if hasattr(goal, 'pose') else goal.goal      # Foxy, later distros
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        self.pose_message({'x': x, 'y': y, 'yaw': yaw}, target.pose)
        goal.planner_id = 'GridBased'
        self.planning = now
        follower = self.follower
        self.planner_client.send_goal_async(goal).add_done_callback(
            lambda f: self.detour_accepted(f, follower, now, index))

    def detour_failed(self, follower, asked, text):
        if follower is self.follower and self.planning == asked:
            self.planning = None
            self.next_detour = time.monotonic() + DETOUR_RETRY_S
            self.get_logger().info('No detour: %s' % text)
            self.set_detour('blocked')

    def detour_accepted(self, future, follower, asked, index):
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('rejected by planner_server')
        except Exception as exc:
            self.detour_failed(follower, asked, exc)
            return
        handle.get_result_async().add_done_callback(lambda f: self.detour_planned(f, follower, asked, index))

    def detour_planned(self, future, follower, asked, index):
        if follower is not self.follower or not follower.active or self.planning != asked:
            return                      # the path ended or the request timed out
        try:
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('the planner found no way around the obstacle')
            way = [(p.pose.position.x, p.pose.position.y) for p in result.result.path.poses]
            poses, planned = detour.splice(self.path_poses, self.path_planned, index, way)
        except Exception as exc:
            self.detour_failed(follower, asked, exc)
            return
        self.planning = None
        self.path_poses, self.path_planned = poses, planned
        self.path_changed = True
        self.nav['plan'] = [pose[:2] for pose in poses[::5] + poses[-1:]]
        self.set_detour('around')

    def end_path(self):
        follower, self.follower = self.follower, None
        self.planning = None
        self.path_changed = False
        self.nav['detour'] = None
        if follower is not None and follower.active:
            follower.cancel()

    # --- navigation ------------------------------------------------------------
    def goal_response(self, future, serial):
        if serial != self.goal_serial:
            return
        handle = future.result()
        if not handle.accepted:
            self.nav.update(state='REJECTED', status_text='Goal rejected by bt_navigator')
            self.write_nav()
            return
        self.goal_handle = handle
        self.nav['state'] = 'ACTIVE'
        self.write_nav()
        handle.get_result_async().add_done_callback(lambda f: self.goal_result(f, serial))

    def goal_result(self, future, serial):
        if serial != self.goal_serial:
            return
        status = future.result().status
        self.nav['state'] = STATUS_NAMES.get(status, str(status))
        self.goal_handle = None
        self.write_nav()

    # --- backend requests --------------------------------------------------------
    def handle_requests(self):
        for path in sorted(self.requests.glob('*.json')):
            try:
                request = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            path.unlink()
            result = {'id': request.get('id'), 'ok': True, 'error': None}
            try:
                result.update(self.process_request(request) or {})
            except Exception as exc:  # reported to the backend, never retried here
                result.update(ok=False, error=str(exc))
            atomic_json(self.acks / ('%s.json' % request.get('id')), result)

    def pose_message(self, request, message):
        message.position.x = float(request['x'])
        message.position.y = float(request['y'])
        yaw = float(request['yaw'])
        message.orientation.z = math.sin(yaw / 2.0)
        message.orientation.w = math.cos(yaw / 2.0)

    def process_request(self, request):
        kind = request.get('type')
        if kind == 'goal':
            if not self.navigator.server_is_ready():
                raise RuntimeError('Nav2 is not ready yet; wait for navigation to finish starting.')
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            self.pose_message(request, goal.pose.pose)
            self.end_path()
            self.goal_serial += 1
            serial = self.goal_serial
            self.goal_handle = None
            self.nav.update(state='PENDING', goal=[request['x'], request['y'], request['yaw']],
                            plan=[], status_text='', cmd_vel=None)
            self.write_nav()
            self.navigator.send_goal_async(goal).add_done_callback(lambda f: self.goal_response(f, serial))
            return None
        if kind == 'path':
            if not self.path_client.server_is_ready():
                raise RuntimeError('Nav2 is not ready yet; wait for navigation to finish starting.')
            poses = [[float(v) for v in pose] for pose in request['poses']]
            self.map_to_odom()              # raises before anything is sent if there is no localization
            self.end_path()
            self.goal_serial += 1           # ignore late answers of an earlier goal
            self.goal_handle = None
            self.path_poses = poses
            self.path_planned = [False] * len(poses)
            self.next_detour = 0.0
            follower = PathFollower(self.send_path, lambda state, text: self.path_report(follower, state, text),
                                    lambda status: STATUS_NAMES.get(status, str(status)))
            self.follower = follower
            self.nav.update(state='PENDING', goal=poses[-1], status_text='', cmd_vel=None,
                            plan=[pose[:2] for pose in poses[::5] + poses[-1:]])
            self.write_nav()
            follower.submit()
            return None
        if kind == 'cancel':
            self.end_path()
            self.goal_serial += 1           # ignore late responses of the cancelled goal
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.goal_handle = None
            self.nav.update(state='CANCELLED', goal=None, plan=[])
            self.write_nav()
            return None
        if kind == 'initial_pose':
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = self.get_clock().now().to_msg()
            self.pose_message(request, message.pose.pose)
            covariance = [0.0] * 36
            covariance[0] = covariance[7] = 0.25 ** 2
            covariance[35] = 0.3 ** 2
            message.pose.covariance = covariance
            self.initial.publish(message)
            return None
        if kind == 'save_map':
            if self.grid is None:
                raise RuntimeError('No map received yet; walk slowly while mapping first.')
            write_map(self.grid, request['path'])
            return {'width': self.grid.info.width, 'height': self.grid.info.height}
        if kind == 'reload_nav_map':
            if not self.nav_map_loader.service_is_ready():
                raise RuntimeError('Nav2 map server is not ready yet.')
            if self.grid is not None:
                self.find_known()
            load = LoadMap.Request()
            load.map_url = str(request['path'])
            future = self.nav_map_loader.call_async(load)
            future.add_done_callback(self.nav_map_loaded)
            return None
        if kind == 'reset_navigation':
            self.end_path()
            self.goal_serial += 1
            self.goal_handle = None
            self.grid = None
            self.occupied = None
            self.nav.update(state='IDLE', goal=None, plan=[], cmd_vel=None, status_text='')
            self.write_nav()
            return None
        raise ValueError('Unknown request type: %s' % kind)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--mount', type=float, nargs=4, metavar=('X', 'Y', 'YAW', 'ROLL'), default=(0, 0, 0, 0))
    parser.add_argument('--box', type=float, nargs=3, metavar=('FRONT', 'REAR', 'HALF_WIDTH'),
                        default=(0.23, 0.23, 0.33))
    args = parser.parse_args()
    x, y, yaw, roll = args.mount
    flipped = abs(abs(roll) - math.pi) < 0.3     # mounted upside down mirrors the scan
    rclpy.init(args=[])
    node = None
    try:
        node = LidarBridge(args.directory, (x, y, yaw, flipped), tuple(args.box))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

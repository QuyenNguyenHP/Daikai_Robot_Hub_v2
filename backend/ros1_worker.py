"""ROS1 Noetic bridge between the lidar/SLAM/navigation graph and the Hub.

Runs in the ROS Python (/usr/bin/python3 with Noetic sourced), never inside the
Unitree backend process. It exchanges bounded latest-sample files with the
backend through one IPC directory:

  scan.json     newest scan as base_link points (one per degree), ~10 Hz
  pose.json     map -> base_link pose, 10 Hz
  map.png/.json newest occupancy grid, at most 1 Hz
  nav.json      move_base state, plan and cmd_vel
  requests/     backend commands (goal, cancel, initial pose, save/load map)
  acks/         one result file per handled request

The worker never sends robot commands. /cmd_vel is only reported; the backend
decides, with its own gates, whether a velocity reaches the robot.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import actionlib
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from sensor_msgs.msg import LaserScan
from PIL import Image

STATUS_NAMES = {0: 'PENDING', 1: 'ACTIVE', 2: 'PREEMPTED', 3: 'SUCCEEDED', 4: 'ABORTED',
                5: 'REJECTED', 6: 'PREEMPTING', 7: 'RECALLING', 8: 'RECALLED', 9: 'LOST'}


def atomic_write(path, data, binary=False):
    tmp = path.with_name('.%s.tmp' % path.name)
    with open(tmp, 'wb' if binary else 'w') as handle:
        handle.write(data)
    os.replace(tmp, path)


def atomic_json(path, payload):
    atomic_write(path, json.dumps(payload, separators=(',', ':')))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def stamp(header):
    return header.stamp.to_sec()


def grid_image(grid):
    """Occupancy values to a grayscale image, row 0 at the top (map y up)."""
    data = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
    image = np.full(data.shape, 205, dtype=np.uint8)          # unknown
    image[(data >= 0) & (data < 25)] = 254                     # free
    image[data >= 65] = 0                                      # occupied
    return np.flipud(image)


def read_map(yaml_path):
    """Read a map_server YAML + PGM into an OccupancyGrid."""
    import yaml
    meta = yaml.safe_load(Path(yaml_path).read_text())
    image_path = Path(meta['image'])
    if not image_path.is_absolute():
        image_path = Path(yaml_path).parent / image_path
    pixels = np.asarray(Image.open(str(image_path)).convert('L'), dtype=np.float64)
    occupancy = (255.0 - pixels) / 255.0
    if meta.get('negate', 0):
        occupancy = 1.0 - occupancy
    data = np.full(pixels.shape, -1, dtype=np.int8)
    data[occupancy > float(meta.get('occupied_thresh', 0.65))] = 100
    data[occupancy < float(meta.get('free_thresh', 0.196))] = 0
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = float(meta['resolution'])
    grid.info.height, grid.info.width = data.shape
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    grid.info.origin.position.x = float(origin[0])
    grid.info.origin.position.y = float(origin[1])
    qx, qy, qz, qw = quaternion(float(origin[2]))
    grid.info.origin.orientation.z, grid.info.origin.orientation.w = qz, qw
    grid.data = np.flipud(data).ravel().tolist()
    return grid


def write_map(grid, yaml_path):
    """Save in map_server format (trinary PGM + YAML)."""
    yaml_path = Path(yaml_path)
    image_path = yaml_path.with_suffix('.pgm')
    image = grid_image(grid)
    header = b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0])
    atomic_write(image_path, header + image.tobytes(), binary=True)
    origin = grid.info.origin
    text = ('image: %s\nresolution: %.6f\norigin: [%.6f, %.6f, %.6f]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n') % (
        image_path.name, grid.info.resolution, origin.position.x, origin.position.y,
        yaw_of(origin.orientation))
    atomic_write(yaml_path, text)


class Bridge:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.requests = self.directory / 'requests'
        self.acks = self.directory / 'acks'
        self.requests.mkdir(parents=True, exist_ok=True)
        self.acks.mkdir(parents=True, exist_ok=True)
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.laser = None                      # (x, y, yaw, flipped) of laser in base_link
        self.last_map = None
        self.last_map_write = 0.0
        self.map_version = 0
        self.saved_map = None                  # OccupancyGrid published latched in navigation
        self.map_publisher = None
        self.nav = {'state': 'IDLE', 'goal': None, 'plan': [], 'cmd_vel': None, 'status_text': ''}
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.goal_active = False
        self.scan_count = 0
        self.scan_rate_started = time.monotonic()
        self.scan_hz = 0.0

        self.initial_publisher = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
        rospy.Subscriber('/scan_filtered', LaserScan, self.on_scan, queue_size=1, buff_size=2 ** 20)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber('/cmd_vel', Twist, self.on_cmd_vel, queue_size=1)
        rospy.Subscriber('/move_base/NavfnROS/plan', NavPath, self.on_plan, queue_size=1)
        rospy.Timer(rospy.Duration(0.1), self.on_timer)

    # --- sensors -----------------------------------------------------------
    def laser_pose(self, frame):
        if self.laser is None:
            transform = self.tf.lookup_transform('base_link', frame, rospy.Time(0), rospy.Duration(0.05))
            t = transform.transform.translation
            q = transform.transform.rotation
            # A laser mounted upside down (roll = pi) mirrors the scan angle.
            flipped = abs(abs(math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))) - math.pi) < 0.3
            self.laser = (t.x, t.y, yaw_of(q), flipped)
        return self.laser

    def on_scan(self, scan):
        received = time.monotonic()
        try:
            lx, ly, lyaw, flipped = self.laser_pose(scan.header.frame_id)
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        if flipped:
            angles = -angles
        valid = np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.05)) & (ranges <= scan.range_max)
        ranges, angles = ranges[valid], angles[valid] + lyaw
        x = lx + ranges * np.cos(angles)
        y = ly + ranges * np.sin(angles)
        # One nearest point per degree around base_link keeps the file small
        # while preserving the closest return in every direction.
        bins = (np.degrees(np.arctan2(y, x)).round().astype(np.int32)) % 360
        distance = np.hypot(x, y)
        order = np.lexsort((distance, bins))
        first = np.ones(order.size, dtype=bool)
        first[1:] = bins[order][1:] != bins[order][:-1]
        keep = order[first]
        points = np.round(np.stack((x[keep], y[keep]), axis=1), 3).tolist()
        self.scan_count += 1
        elapsed = received - self.scan_rate_started
        if elapsed >= 2.0:
            self.scan_hz = self.scan_count / elapsed
            self.scan_count = 0
            self.scan_rate_started = received
        atomic_json(self.directory / 'scan.json', {
            'received_at': received, 'stamp': stamp(scan.header), 'seq': scan.header.seq,
            'frame_id': scan.header.frame_id, 'raw_points': int(valid.sum()),
            'hz': round(self.scan_hz, 2), 'points': points,
        })

    def on_map(self, grid):
        self.last_map = grid

    def on_cmd_vel(self, twist):
        self.nav['cmd_vel'] = {'vx': twist.linear.x, 'vy': twist.linear.y, 'wz': twist.angular.z,
                               'received_at': time.monotonic()}
        self.write_nav()

    def update_goal_state(self):
        if not self.goal_active:
            return
        state = self.client.get_state()
        self.nav['state'] = STATUS_NAMES.get(state, str(state))
        self.nav['status_text'] = self.client.get_goal_status_text()
        if state in (2, 3, 4, 5, 8, 9):
            self.goal_active = False
        self.write_nav()

    def on_plan(self, path):
        poses = path.poses[::5] + path.poses[-1:]
        self.nav['plan'] = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in poses]
        self.write_nav()

    def write_nav(self):
        atomic_json(self.directory / 'nav.json', dict(self.nav, updated_at=time.monotonic()))

    # --- periodic ------------------------------------------------------------
    def on_timer(self, _event):
        now = time.monotonic()
        try:
            transform = self.tf.lookup_transform('map', 'base_link', rospy.Time(0))
            t = transform.transform.translation
            age = (rospy.Time.now() - transform.header.stamp).to_sec()
            atomic_json(self.directory / 'pose.json', {
                'x': round(t.x, 3), 'y': round(t.y, 3), 'yaw': round(yaw_of(transform.transform.rotation), 4),
                'tf_age_s': round(age, 3), 'updated_at': now})
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            pass
        if self.last_map is not None and now - self.last_map_write >= 1.0:
            grid = self.last_map
            self.last_map = None
            self.last_map_write = now
            self.map_version += 1
            image = Image.fromarray(grid_image(grid))
            tmp = self.directory / '.map.png.tmp'
            image.save(str(tmp), format='PNG')
            os.replace(tmp, self.directory / 'map.png')
            self.current_grid = grid
            origin = grid.info.origin
            atomic_json(self.directory / 'map.json', {
                'version': self.map_version, 'width': grid.info.width, 'height': grid.info.height,
                'resolution': grid.info.resolution, 'origin_x': origin.position.x,
                'origin_y': origin.position.y, 'origin_yaw': yaw_of(origin.orientation), 'updated_at': now})
        self.update_goal_state()
        self.handle_requests()
        atomic_json(self.directory / 'worker.json', {'updated_at': now, 'pid': os.getpid()})

    # --- backend requests ------------------------------------------------------
    def handle_requests(self):
        for path in sorted(self.requests.glob('*.json')):
            try:
                request = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            path.unlink()
            result = {'id': request.get('id'), 'ok': True, 'error': None}
            try:
                result.update(self.handle(request) or {})
            except Exception as exc:  # reported to the backend, never retried here
                result.update(ok=False, error=str(exc))
            atomic_json(self.acks / ('%s.json' % request.get('id')), result)

    def handle(self, request):
        kind = request.get('type')
        if kind == 'goal':
            if not self.client.wait_for_server(rospy.Duration(0.5)):
                raise RuntimeError('move_base is not ready yet.')
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = 'map'
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = float(request['x'])
            goal.target_pose.pose.position.y = float(request['y'])
            _, _, qz, qw = quaternion(float(request['yaw']))
            goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w = qz, qw
            self.nav.update(state='PENDING', goal=[request['x'], request['y'], request['yaw']],
                            plan=[], status_text='', cmd_vel=None)
            self.client.send_goal(goal)
            self.goal_active = True
            self.write_nav()
            return None
        if kind == 'cancel':
            self.client.cancel_all_goals()
            self.goal_active = False
            self.nav.update(state='CANCELLED', goal=None, plan=[])
            self.write_nav()
            return None
        if kind == 'initial_pose':
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp = rospy.Time.now()
            message.pose.pose.position.x = float(request['x'])
            message.pose.pose.position.y = float(request['y'])
            _, _, qz, qw = quaternion(float(request['yaw']))
            message.pose.pose.orientation.z, message.pose.pose.orientation.w = qz, qw
            covariance = [0.0] * 36
            covariance[0] = covariance[7] = 0.25 ** 2
            covariance[35] = 0.3 ** 2
            message.pose.covariance = covariance
            self.initial_publisher.publish(message)
            return None
        if kind == 'save_map':
            grid = getattr(self, 'current_grid', None)
            if grid is None:
                raise RuntimeError('No map received yet; walk slowly while mapping first.')
            write_map(grid, request['path'])
            return {'width': grid.info.width, 'height': grid.info.height}
        if kind == 'load_map':
            grid = read_map(request['path'])
            if self.map_publisher is None:
                self.map_publisher = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
            grid.header.stamp = rospy.Time.now()
            self.map_publisher.publish(grid)
            self.saved_map = grid
            return {'width': grid.info.width, 'height': grid.info.height}
        if kind == 'unload_map':
            if self.map_publisher is not None:
                self.map_publisher.unregister()
                self.map_publisher = None
            self.saved_map = None
            if self.goal_active:
                self.client.cancel_all_goals()
                self.goal_active = False
            self.nav.update(state='IDLE', goal=None, plan=[], cmd_vel=None)
            self.write_nav()
            return None
        raise ValueError('Unknown request type: %s' % kind)


def main():
    directory = sys.argv[1]
    rospy.init_node('hub_lidar_bridge', anonymous=False, disable_signals=False)
    Bridge(directory)
    rospy.spin()


if __name__ == '__main__':
    main()

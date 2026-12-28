"""ROS2 node: D415 depth to obstacles for Nav2 and the Hub gate.

Runs in the ROS Python, in its own process, so image work never delays the lidar
scan the gate depends on. It never sends robot commands.

  aligned depth image + CameraInfo  newest frame only, processed at 10 Hz
  /depth_scan                       remembered obstacles around base_link (costmaps)
  depth.json                        the same obstacles for the Hub gate and page
  depth.jpg, color.jpg              pictures: red obstacle in the front corridor of the
                                    gate, orange at its edge, yellow beside it, green free floor ahead
  recorded.json                     with --record (while mapping): low obstacles in the map frame
  depth_requests/ -> depth_acks/    floor calibration, new mount
"""
import argparse
import json
import math
import os
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image as Picture
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from backend.features.robot_navigation import depth_obstacles as obstacles
from backend.features.robot_navigation.low_obstacles import MapRecorder
from backend.shared.camera.ros2_camera import TOPICS

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
SCAN_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
MAX_FRAME_AGE = 0.4
POSE_WAIT_S = 1.0          # rf2o publishes odom -> base_link after the image was taken
POSE_MAX_AGE = 0.6
PICTURE_PERIOD = 0.4
RECORD_PERIOD = 1.0
FLOOR_FRAMES = 3           # frames in a row without free floor before it is reported
COLOURS = {'free': (40, 170, 110), 'beside': (255, 205, 70), 'edge': (255, 130, 30), 'ahead': (255, 70, 80), 'stop': (255, 255, 255)}
SCAN_RANGE = 3.6


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def write(path, data):
    tmp = path.with_name('.%s.tmp' % path.name)
    if isinstance(data, bytes):
        tmp.write_bytes(data)
    else:
        tmp.write_text(json.dumps(data, separators=(',', ':'), allow_nan=False))
    os.replace(str(tmp), str(path))


def metric(message):
    """Depth image in metres, without cv_bridge."""
    if message.encoding in ('16UC1', 'mono16'):
        kind, scale = np.uint16, 0.001
    elif message.encoding == '32FC1':
        kind, scale = np.float32, 1.0
    else:
        raise ValueError('Unsupported depth encoding: ' + message.encoding)
    rows = np.frombuffer(message.data, dtype=kind).reshape(message.height, message.step // kind().itemsize)
    return rows[:, :message.width].astype(np.float32) * scale


class DepthNode(Node):
    def __init__(self, directory, box, record=False):
        super().__init__('robot_hub_depth_obstacles')
        self.directory = Path(directory)
        self.requests = self.directory / 'depth_requests'
        self.acks = self.directory / 'depth_acks'
        self.box = box
        self.mount = None
        self.load_mount()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.image = None
        self.info = None
        self.color = None
        self.last_stamp = 0.0
        self.last_picture = 0.0
        self.recent = deque(maxlen=5)      # (time, camera points) for the calibration
        self.waiting = deque(maxlen=10)    # frames waiting for the robot pose at their time
        self.memory = obstacles.ObstacleMemory()
        self.recorder = MapRecorder() if record else None
        self.unrecorded = deque(maxlen=10)  # frames waiting for the map pose at their time
        self.last_record = 0.0
        self.floor_missing = FLOOR_FRAMES   # not free until seen
        self.times = deque(maxlen=20)
        self.state = {'captured_at': 0.0}
        self.scan = self.create_publisher(LaserScan, '/depth_scan', SCAN_QOS)
        self.create_subscription(Image, TOPICS['aligned_depth'], self.on_image, SENSOR_QOS)
        self.create_subscription(Image, TOPICS['color'], self.on_color, SENSOR_QOS)
        self.create_subscription(CameraInfo, TOPICS['aligned_depth_info'], self.on_info, SENSOR_QOS)
        self.create_timer(0.1, self.on_timer)

    def on_image(self, message):
        self.image = message

    def on_color(self, message):
        self.color = message

    def on_info(self, message):
        self.info = message

    def load_mount(self):
        try:
            self.mount = obstacles.validate_mount(json.loads((self.directory / 'depth_mount.json').read_text()))
        except (OSError, ValueError):
            self.mount = None

    def pose(self, stamp, frame='odom'):
        """((x, y, yaw), stamp) of base_link in `frame`; raises when TF has none."""
        found = self.tf.lookup_transform(frame, 'base_link', stamp)
        t, q = found.transform.translation, found.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (t.x, t.y, yaw), found.header.stamp

    def on_timer(self):
        self.handle_requests()
        try:
            self.process()
            self.write_record()
        except Exception as exc:           # shown on the page; stale data then stops the robot
            self.state = {'captured_at': 0.0, 'error': str(exc)}
            write(self.directory / 'depth.json', self.state)
            self.get_logger().error('Depth: %s' % exc)

    def process(self):
        message, info = self.image, self.info
        if message is None or info is None:
            return
        self.image = None
        wall = self.get_clock().now().nanoseconds * 1e-9
        stamp = seconds(message.header.stamp)
        age = wall - stamp
        if stamp <= self.last_stamp or not 0 <= age <= MAX_FRAME_AGE:
            return
        self.last_stamp = stamp
        now = time.monotonic()
        if (info.width, info.height) != (message.width, message.height):
            # The RealSense driver now and then publishes one frame that is not
            # aligned (480x270). Skip it; the last state ages and stops the robot
            # if no good frame follows.
            if self.times and now - self.times[-1] < MAX_FRAME_AGE:
                return
            raise ValueError('Depth image and CameraInfo sizes differ.')
        captured_at = now - age
        k = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        if not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise ValueError('CameraInfo has invalid intrinsics.')
        image = metric(message)
        points, valid = obstacles.camera_points(image, k)
        self.recent.append((now, points[::max(1, len(points) // 8000)]))
        self.times.append(now)
        state = {'captured_at': captured_at, 'calibrated': self.mount is not None,
                 'valid_ratio': round(valid, 3), 'blind': valid < obstacles.MIN_VALID_RATIO,
                 'hz': round((len(self.times) - 1) / (self.times[-1] - self.times[0]), 1) if len(self.times) > 1 else 0.0,
                 'pose_ok': False, 'floor': False, 'points': []}
        marks = None
        if self.mount is not None:
            state['view'] = obstacles.describe(self.mount, k, message.height)
            normal, height, state['floor'] = obstacles.corrected(points, self.mount)
            base = obstacles.to_base(points, normal, height, self.mount['forward'])
            obstacle, floor = obstacles.classify(base, self.box)
            marks = (base, obstacle, floor)
            state['floor_ahead'] = self.floor_ahead(base[floor, :2], normal, height, k, message.height)
            self.waiting.append((message.header.stamp, now, base[obstacle, :2], base[floor, :2]))
            if self.recorder is not None:
                # Without the floor in the picture the heights are too uncertain for a map.
                if state['floor']:
                    self.unrecorded.append(self.waiting[-1])
                self.replay(self.unrecorded, now, 'map', self.recorder)
            remembered = self.remember(now)
            state['pose_ok'] = remembered is not None
            # This frame's obstacles count at once, before the pose at its time is known.
            fresh = (obstacles.cells(base[obstacle, :2], obstacles.CELL_POINTS) + 0.5) * obstacles.CELL_M
            both = fresh if remembered is None else np.concatenate((fresh, remembered))
            state['points'] = np.round(both, 3).tolist()
        self.state = state
        write(self.directory / 'depth.json', state)
        if now - self.last_picture >= PICTURE_PERIOD:
            self.last_picture = now
            self.picture(image, marks)

    def replay(self, waiting, now, frame, memory):
        """Hand waiting frames to `memory` once the robot pose at their time is known."""
        while waiting:
            stamp, received, obstacle, floor = waiting[0]
            try:
                pose, _ = self.pose(Time.from_msg(stamp), frame)
            except Exception:              # not known yet
                if now - received <= POSE_WAIT_S:
                    break
                waiting.popleft()          # never known: do not guess where it was
                continue
            waiting.popleft()
            memory.update(obstacle, floor, pose, received)

    def write_record(self):
        now = time.monotonic()
        if self.recorder is None or not self.recorder.changed or now - self.last_record < RECORD_PERIOD:
            return
        self.last_record = now
        self.recorder.changed = False
        write(self.directory / 'recorded.json', {'version': time.time_ns() // 1000000,
                                                 'points': np.round(self.recorder.points(), 3).tolist()})

    def remember(self, now):
        """Update the memory, publish it for the costmaps, return it in base_link."""
        self.replay(self.waiting, now, 'odom', self.memory)
        try:
            pose, stamp = self.pose(Time())
        except Exception:
            return None
        if self.get_clock().now().nanoseconds * 1e-9 - seconds(stamp) > POSE_MAX_AGE:
            return None
        points = self.memory.points(pose)
        scan = LaserScan()
        scan.header.frame_id = 'base_link'
        scan.header.stamp = stamp
        scan.angle_min = obstacles.FIRST_BIN
        scan.angle_increment = 2 * math.pi / obstacles.SCAN_BINS
        scan.angle_max = obstacles.FIRST_BIN + scan.angle_increment * (obstacles.SCAN_BINS - 1)
        scan.range_min, scan.range_max = 0.05, SCAN_RANGE
        scan.ranges = obstacles.virtual_scan(points).astype(np.float32).tolist()
        self.scan.publish(scan)
        return points

    def floor_ahead(self, floor, normal, height, k, rows):
        lane = self.lane()
        if lane is None:
            return {'share': 0.0, 'clear': False}
        view = obstacles.describe({'normal': normal, 'height': height, 'forward': self.mount['forward']}, k, rows)
        share = obstacles.floor_share(floor, view['floor_visible_from_m'], lane)
        self.floor_missing = 0 if share >= obstacles.MIN_FLOOR_SHARE else self.floor_missing + 1
        return {'share': round(share, 2), 'clear': self.floor_missing < FLOOR_FRAMES}

    def lane(self):
        try:
            return json.loads((self.directory / 'depth_lane.json').read_text())
        except (OSError, ValueError):
            return None

    def picture(self, image, marks):
        """The depth and the colour picture with the same marks; both show the same pixels."""
        small = image[::2, ::2]
        valid = np.isfinite(small) & (small >= obstacles.MIN_DEPTH) & (small <= obstacles.MAX_DEPTH)
        shade = np.where(valid, 220 - 180 * np.clip(small / obstacles.MAX_DEPTH, 0, 1), 12).astype(np.uint8)
        depth = np.stack([shade] * 3, axis=2)
        color = self.color
        # The camera's own colour image, aligned with the depth; a wrong-size frame is skipped.
        if color is not None and (color.encoding not in ('rgb8', 'bgr8')
                                  or (color.height, color.width) != image.shape):
            color = None
        if color is not None:
            rows = np.frombuffer(color.data, dtype=np.uint8).reshape(color.height, color.step)
            color = rows[:, :color.width * 3].reshape(color.height, color.width, 3)[:, :, ::-1 if color.encoding == 'bgr8' else 1]
            color = color.copy()
        lane = self.lane()
        if marks is not None and lane is not None:
            rows, columns = np.nonzero(valid)
            for name, mask in obstacles.lane_marks(*marks, lane).items():
                y, x = rows[mask], columns[mask]
                depth[y, x] = COLOURS[name]
                if color is not None:
                    strength = {'free': 0.25, 'stop': 0.9}.get(name, 0.5)
                    tint = np.asarray(COLOURS[name]) * strength
                    for dy in (0, 1):
                        for dx in (0, 1):
                            at = (np.minimum(2 * y + dy, color.shape[0] - 1), np.minimum(2 * x + dx, color.shape[1] - 1))
                            color[at] = color[at] * (1 - strength) + tint
        self.save('depth.jpg', Picture.fromarray(depth).resize((depth.shape[1] * 2, depth.shape[0] * 2), Picture.NEAREST))
        if color is not None:
            self.save('color.jpg', Picture.fromarray(color))

    def save(self, name, picture):
        tmp = self.directory / ('.%s.tmp' % name)
        picture.save(str(tmp), format='JPEG', quality=80)
        os.replace(str(tmp), str(self.directory / name))

    def handle_requests(self):
        for path in sorted(self.requests.glob('*.json')):
            try:
                request = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            path.unlink()
            result = {'id': request.get('id'), 'ok': True, 'error': None}
            try:
                result.update(self.process_request(request))
            except Exception as exc:       # reported to the backend, never retried here
                result.update(ok=False, error=str(exc))
            write(self.acks / ('%s.json' % request.get('id')), result)

    def process_request(self, request):
        if request.get('type') == 'calibrate':
            now = time.monotonic()
            frames = [points for at, points in self.recent if now - at <= 2.0]
            if len(frames) < 3:
                raise obstacles.CalibrationError('No fresh depth frames. Start the D415 with RGB + Depth first.')
            mount, share = obstacles.calibrate(np.concatenate(frames))
            return {'mount': mount, 'floor_share': round(share, 3)}
        if request.get('type') == 'mount':
            self.load_mount()
            self.memory.clear()
            self.waiting.clear()
            if self.recorder is not None:  # placed with the old mount
                self.recorder.clear()
                self.unrecorded.clear()
            return {}
        raise ValueError('Unknown request type: %s' % request.get('type'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--box', type=float, nargs=3, default=(0.23, 0.23, 0.33))
    parser.add_argument('--record', action='store_true', help='collect low obstacles for the map being made')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = DepthNode(args.directory, tuple(args.box), args.record)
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

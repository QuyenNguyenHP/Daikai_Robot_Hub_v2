"""ROS-only processes. Never import Unitree SDK or send robot commands here."""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from backend.shared.camera.ros2_camera import TOPICS

QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
MAX_AGE = 0.4


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def atomic_json(path, payload):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(payload, allow_nan=False))
    os.replace(str(temporary), str(path))


class CameraBridge(Node):
    def __init__(self, directory, bridge_hz=20):
        super().__init__('robot_hub_camera_bridge')
        self.directory = Path(directory)
        self.cv = CvBridge()
        self.latest = {}
        self.sequence = 0
        self.last_key = None
        self.last_color_at = 0.0
        self.error = None
        for key, kind in (('color', Image), ('aligned_depth', Image), ('aligned_depth_info', CameraInfo)):
            self.create_subscription(kind, TOPICS[key], lambda msg, key=key: self.latest.__setitem__(key, msg), QOS)
        self.create_timer(1.0 / bridge_hz, self.process)
        self.create_timer(0.5, self.status)

    def process(self):
        color = self.latest.get('color')
        if color is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        color_stamp = stamp(color)
        age = now - color_stamp
        if not 0 <= age <= MAX_AGE:
            return
        depth = self.latest.get('aligned_depth')
        info = self.latest.get('aligned_depth_info')
        depth_ok = (depth is not None and info is not None
                    and 0 <= now - stamp(depth) <= MAX_AGE
                    and abs(stamp(depth) - color_stamp) <= 0.08
                    and (info.width, info.height) == (color.width, color.height)
                    and (depth.width, depth.height) == (color.width, color.height)
                    and abs(stamp(info) - stamp(depth)) <= 0.08
                    and info.header.frame_id == color.header.frame_id
                    and depth.header.frame_id == info.header.frame_id)
        key = (color_stamp, stamp(depth) if depth_ok else None)
        if key == self.last_key:
            return
        try:
            bgr = self.cv.imgmsg_to_cv2(color, 'bgr8')
            metric = np.empty((0, 0), np.float32)
            k = np.empty((0, 0), np.float32)
            if depth_ok:
                metric = self.cv.imgmsg_to_cv2(depth, 'passthrough').astype(np.float32)
                if depth.encoding == '16UC1':
                    metric *= 0.001  # ROS RealSense depth images are millimetres.
                elif depth.encoding != '32FC1':
                    raise ValueError('Unsupported depth encoding: ' + depth.encoding)
                k = np.asarray(info.k, dtype=np.float32).reshape(3, 3)
            self.sequence += 1
            path = self.directory / 'frame.npz'
            # Atomic, uncompressed, single newest frame; no queue and no pickle.
            with (self.directory / 'frame.tmp').open('wb') as output:
                np.savez(output, sequence=self.sequence, color=bgr, depth=metric, k=k,
                         captured_at=time.monotonic() - age,
                         depth_captured_at=time.monotonic() - (now - stamp(depth)) if depth_ok else 0.0)
            os.replace(str(self.directory / 'frame.tmp'), str(path))
            self.last_key = key
            self.last_color_at = time.monotonic() - age
            # Camera freshness must follow frames, not the 0.5-second graph
            # snapshot. Keep the source age, never a status heartbeat timestamp.
            atomic_json(self.directory / 'frame_status.json', {
                'captured_at': self.last_color_at, 'sequence': self.sequence,
            })
            self.error = None
        except Exception as exc:
            self.error = str(exc)

    def status(self):
        available = dict(self.get_topic_names_and_types())
        streams = {}
        for key, topic in TOPICS.items():
            streams[key] = {'topic': topic, 'types': available.get(topic, []),
                            'publishers': self.count_publishers(topic)}
        atomic_json(self.directory / 'status.json', {
            'updated_at': time.monotonic(), 'color_received_at': self.last_color_at,
            'sequence': self.sequence, 'streams': streams, 'error': self.error,
        })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['bridge'])
    parser.add_argument('path')
    parser.add_argument('--bridge-hz', type=int, choices=(20, 30), default=20)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = CameraBridge(args.path, args.bridge_hz)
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

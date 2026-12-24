"""ROS-only processes. Never import Unitree SDK or send robot commands here."""
import argparse
import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from backend.shared.camera.ros2_camera import TOPICS
from backend.shared.vision.gesture_landmarks import index_points_down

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
        self.create_subscription(String, TOPICS['gesture'], self.gesture, QOS)
        self.create_timer(1.0 / bridge_hz, self.process)
        self.create_timer(0.5, self.status)

    def gesture(self, message):
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                return
            payload['received_at'] = time.monotonic()
            # Preserve the camera header; file writes and heartbeats cannot renew its age.
            atomic_json(self.directory / 'gesture.json', payload)
        except (ValueError, TypeError, OSError):
            return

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
            'conflicting_controllers': [topic for topic in
                ('/marker_forward/command', '/gesture_motion/command', '/hand_gesture/action_request')
                if self.count_publishers(topic) > 0],
        })


CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
               (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
               (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]


class HandGestureNode(Node):
    def __init__(self, model, directory):
        super().__init__('robot_hub_hand_gesture')
        import mediapipe as mp
        self.mp = mp
        from backend.shared.vision.gesture_options import recognizer_options
        self.engine = mp.tasks.vision.GestureRecognizer.create_from_options(recognizer_options(mp, model))
        self.cv = CvBridge()
        self.directory = Path(directory)
        self.latest = None
        self.last_stamp = 0.0
        self.last_ms = 0
        self.last_at = 0.0
        self.results = self.create_publisher(String, TOPICS['gesture'], QOS)
        self.images = self.create_publisher(Image, TOPICS['gesture_image'], QOS)
        self.create_subscription(Image, TOPICS['color'], self.on_image, QOS)
        self.create_timer(1.0 / 30.0, self.process)
        self.create_timer(0.1, self.watchdog)

    def on_image(self, message):
        self.latest = message

    def publish(self, message, hands, status):
        selected = max(hands, key=lambda h: h['score'], default={})
        payload = {
            'header': {'stamp': {'sec': message.header.stamp.sec, 'nanosec': message.header.stamp.nanosec},
                       'frame_id': message.header.frame_id},
            'status': status, 'hands': hands,
            'gesture': selected.get('gesture', 'No_Hand'), 'confidence': selected.get('score', 0.0),
        }
        self.results.publish(String(data=json.dumps(payload, allow_nan=False)))

    def process(self):
        message, self.latest = self.latest, None
        if message is None:
            return
        source = stamp(message)
        age = self.get_clock().now().nanoseconds * 1e-9 - source
        if source <= self.last_stamp or not 0 <= age <= MAX_AGE:
            self.publish(message, [], 'STALE_CAMERA')
            return
        self.last_stamp = source
        self.last_message = message
        self.last_at = time.monotonic()
        try:
            bgr = self.cv.imgmsg_to_cv2(message, 'bgr8').copy()
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            self.last_ms = max(self.last_ms + 1, int(time.monotonic() * 1000))
            result = self.engine.recognize_for_video(
                self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb), self.last_ms)
            if not 0 <= self.get_clock().now().nanoseconds * 1e-9 - source <= MAX_AGE:
                self.publish(message, [], 'INFERENCE_RESULT_TOO_OLD')
                return
            hands = []
            for index, landmarks in enumerate(result.hand_landmarks):
                top = max(result.gestures[index], key=lambda item: item.score, default=None)
                score = float(top.score) if top is not None else 0.0
                gesture = top.category_name if top is not None and math.isfinite(score) and score >= 0.6 else 'None'
                points = [{'x': float(p.x), 'y': float(p.y), 'z': float(p.z)} for p in landmarks]
                if not all(math.isfinite(v) for p in points for v in p.values()):
                    continue
                if gesture in ('None', 'Pointing_Up') and index_points_down(points, bgr.shape[1], bgr.shape[0]):
                    # A geometric match is binary and supplies no model probability.
                    gesture, score = 'Pointing_Down', 1.0
                hands.append({'gesture': gesture, 'score': score if gesture != 'None' else 0.0,
                              'landmarks': points})
                pixels = [(int(p.x * bgr.shape[1]), int(p.y * bgr.shape[0])) for p in landmarks]
                for a, b in CONNECTIONS:
                    cv2.line(bgr, pixels[a], pixels[b], (0, 200, 0), 2)
                for point in pixels:
                    cv2.circle(bgr, point, 3, (0, 0, 255), -1)
                cv2.putText(bgr, gesture, (10, 30 + index * 25), 0, 0.7, (0, 255, 255), 2)
            annotated = self.cv.cv2_to_imgmsg(bgr, 'bgr8')
            annotated.header = message.header
            self.images.publish(annotated)
            ok, jpeg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                temporary = self.directory / 'gesture.tmp'
                temporary.write_bytes(jpeg.tobytes())
                os.replace(str(temporary), str(self.directory / 'gesture.jpg'))
            self.publish(message, hands, 'TRACKING' if hands else 'NO_HAND')
        except Exception as exc:
            self.publish(message, [], 'ERROR: ' + str(exc))
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)

    def watchdog(self):
        if self.last_at and time.monotonic() - self.last_at > MAX_AGE:
            self.publish(self.last_message, [], 'STALE_CAMERA')

    def destroy_node(self):
        self.engine.close()
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['bridge', 'gesture'])
    parser.add_argument('path')
    parser.add_argument('directory', nargs='?')
    parser.add_argument('--bridge-hz', type=int, choices=(20, 30), default=20)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = CameraBridge(args.path, args.bridge_hz) if args.mode == 'bridge' else HandGestureNode(args.path, args.directory)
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

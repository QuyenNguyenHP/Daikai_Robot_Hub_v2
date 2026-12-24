"""Optional native ROS2 smoke check with synthetic RGB/depth, no USB or robot SDK.

Run using the ROS Python/environment described in backend/ROS2.md.
"""
import argparse
import json
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from backend.shared.camera.ros2_camera import TOPICS, Ros2CameraService, Ros2Capture


class SyntheticCamera(Node):
    def __init__(self):
        super().__init__('robot_hub_synthetic_test_camera')
        self.cv = CvBridge()
        self.publish_depth = True
        self.publish_color = True
        self.color = self.create_publisher(Image, TOPICS['color'], qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, TOPICS['aligned_depth'], qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, TOPICS['aligned_depth_info'], qos_profile_sensor_data)
        self.timer = self.create_timer(1 / 30, self.tick)

    def tick(self):
        if not self.publish_color:
            return
        color = self.cv.cv2_to_imgmsg(np.full((240, 320, 3), 150, np.uint8), 'bgr8')
        color.header.stamp = self.get_clock().now().to_msg()
        color.header.frame_id = 'camera_color_optical_frame'
        self.color.publish(color)
        if not self.publish_depth:
            return
        depth = self.cv.cv2_to_imgmsg(np.full((240, 320), 2000, np.uint16), '16UC1')
        depth.header = color.header
        info = CameraInfo()
        info.header = color.header
        info.width, info.height = 320, 240
        info.k = [200., 0., 160., 0., 200., 120., 0., 0., 1.]
        self.depth.publish(depth)
        self.info.publish(info)


def wait_for(predicate, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.05)
    raise AssertionError('ROS2 condition did not become ready')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--recognition', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = SyntheticCamera()
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    service = Ros2CameraService()
    frames = 0
    try:
        for cycle in range(2):
            node.publish_color = node.publish_depth = True
            service.start(external=True)
            wait_for(lambda: service.status()['connected'])
            capture = Ros2Capture(service)
            capture.start()
            try:
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    color, mask, points = capture.read()
                    assert np.all(color == 150)
                    assert np.all(mask == 1)
                    np.testing.assert_allclose(points[120, 160], [0, 0, 2])
                    frames += 1
                    assert service.status()['connected']
                node.publish_depth = False
                time.sleep(0.5)
                try:
                    capture.read(need_depth=True)
                    raise AssertionError('Stale depth was accepted')
                except TimeoutError:
                    pass
                capture.read(need_depth=False)  # RGB stays usable without depth.
                node.publish_depth = True
                if args.recognition and cycle == 0:
                    service.start_gesture()
                    wait_for(lambda: service.gesture().get('status') == 'NO_HAND', timeout=25)
                    assert next(service.gesture_stream()).startswith(b'--frame')
                    service.stop_gesture()
                node.publish_color = False
                time.sleep(0.6)
                assert not service.status()['connected']
                try:
                    capture.read(need_depth=False)
                    raise AssertionError('Stale RGB was accepted')
                except TimeoutError:
                    pass
            finally:
                capture.stop()
            service.stop()
            assert not service.status()['running']
        print(json.dumps({'cycles': 2, 'fresh_frames': frames, 'stale_depth_rejected': True,
                          'stale_rgb_rejected': True, 'recognition_checked': args.recognition}))
    except Exception:
        print(json.dumps(service.status()), file=sys.stderr, flush=True)
        raise
    finally:
        service.shutdown()
        rclpy.shutdown()
        thread.join(2)
        node.destroy_node()


if __name__ == '__main__':
    main()

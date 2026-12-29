"""D415 mount file and worker requests. No ROS, no robot motion."""
import json
import os
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock

from backend.features.lidar_slam.lidar_gate import DEFAULT_SETTINGS
from backend.features.robot_navigation.depth_monitor import DepthMonitor

NORMAL = [0.0, -0.8660254, -0.5]


class DepthMonitorTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.request = Mock(return_value={'mount': {'normal': NORMAL, 'height': 1.3, 'forward': 0.0},
                                          'floor_share': 0.6})
        self.monitor = DepthMonitor(lambda name: {}, lambda name: self.root / name, lambda name: True, self.request)
        self.monitor.mount_file = self.root / 'data' / 'mount.json'

    def test_calibration_is_saved_applied_and_keeps_the_forward_offset(self):
        self.assertIsNone(self.monitor.mount())
        shown = self.monitor.calibrate()
        self.assertAlmostEqual(shown['pitch_deg'], 30, delta=0.1)
        self.monitor.set_forward(0.12)
        self.monitor.calibrate()
        self.assertEqual(self.monitor.mount()['forward'], 0.12)
        self.assertEqual(json.loads((self.root / 'depth_mount.json').read_text())['forward'], 0.12)
        self.assertEqual([call.args[0] for call in self.request.call_args_list],
                         ['calibrate', 'mount', 'mount', 'calibrate', 'mount'])

    def test_offset_needs_a_calibration_and_a_sane_value(self):
        with self.assertRaises(ValueError):
            self.monitor.set_forward(0.1)
        self.monitor.calibrate()
        with self.assertRaises(ValueError):
            self.monitor.set_forward(0.9)

    def test_implausible_calibration_is_not_saved(self):
        self.request.return_value = {'mount': {'normal': NORMAL, 'height': 5, 'forward': 0}}
        with self.assertRaises(ValueError):
            self.monitor.calibrate()
        self.assertIsNone(self.monitor.mount())

    def test_prepare_removes_the_frame_of_an_earlier_session(self):
        (self.root / 'depth.json').write_text('{}')
        self.monitor.prepare(DEFAULT_SETTINGS)
        lane = json.loads((self.root / 'depth_lane.json').read_text())
        self.assertAlmostEqual(lane['half_width'], 0.30)
        self.assertAlmostEqual(lane['edge'], 0.35)
        self.assertAlmostEqual(lane['stop'], 0.7)
        self.assertFalse((self.root / 'depth.json').exists())
        self.assertTrue((self.root / 'depth_requests').is_dir())

    def test_picture_is_whole_while_the_worker_replaces_it(self):
        self.assertIsNone(self.monitor.picture())
        sizes = (1000, 90000)
        target, tmp, done = self.root / 'color.jpg', self.root / '.color.jpg.tmp', threading.Event()

        def write():
            count = 0
            while not done.is_set():
                tmp.write_bytes(bytes([count % 2]) * sizes[count % 2])
                os.replace(str(tmp), str(target))
                count += 1

        tmp.write_bytes(bytes(sizes[0]))
        os.replace(str(tmp), str(target))
        writer = threading.Thread(target=write)
        writer.start()
        try:
            for _ in range(2000):
                picture = self.monitor.picture()
                self.assertEqual(picture, picture[:1] * sizes[picture[0]])
        finally:
            done.set()
            writer.join()


if __name__ == '__main__':
    unittest.main()

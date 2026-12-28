"""Low obstacles recorded with a map: evidence, files, planner map and editor. No ROS."""
import base64
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np

from backend.features.lidar_slam import map_files
from backend.features.lidar_slam.drawn_path import PathError
from backend.features.lidar_slam.service import Ros2LidarError, Ros2LidarService
from backend.features.robot_navigation import low_obstacles as low

PLACE = (0.05, -2.0, -1.5)                      # resolution, origin of the 80 x 60 cell map
CHAIR = [[1.025, 0.025], [1.025, 0.075]]


def patch(x, y, size=0.1):
    """A dense square of points around (x, y)."""
    side = np.arange(-size / 2, size / 2, 0.01) + 0.005
    return np.stack([v.ravel() for v in np.meshgrid(x + side, y + side)], axis=1)


class RecorderTests(unittest.TestCase):
    def run_frames(self, recorder, seconds, obstacle, floor, start=0.0, turn=0.0, pose=(0.0, 0.0)):
        for i in range(int(seconds * 10)):
            recorder.update(obstacle, floor, (pose[0], pose[1], turn * i * 0.1), start + i * 0.1)

    def test_an_object_seen_for_two_seconds_is_kept_at_its_map_position(self):
        recorder = low.MapRecorder()
        for i in range(25):                      # walking towards a box at map x = 2.5 m
            x = i * 0.03
            recorder.update(patch(2.5 - x, 0.5), np.empty((0, 2)), (x, 0.0, 0.0), i * 0.1)
        points = recorder.points()
        self.assertGreater(len(points), 0)
        self.assertLess(np.abs(points - [2.5, 0.5]).max(), 0.11)

    def test_a_person_walking_past_is_not_kept(self):
        recorder = low.MapRecorder()
        for i in range(30):                      # 0.8 m/s across the picture
            recorder.update(patch(1.5, -1.2 + 0.08 * i, 0.4), np.empty((0, 2)), (0, 0, 0), i * 0.1)
        self.assertEqual(len(recorder.points()), 0)

    def test_floor_seen_again_removes_an_object(self):
        recorder = low.MapRecorder()
        self.run_frames(recorder, 10, patch(1.5, 0), np.empty((0, 2)))
        self.assertGreater(len(recorder.points()), 0)
        self.run_frames(recorder, 3, np.empty((0, 2)), patch(1.5, 0, 0.4), start=10)
        self.assertEqual(len(recorder.points()), 0)

    def test_fast_turns_and_far_points_are_not_recorded(self):
        recorder = low.MapRecorder()
        self.run_frames(recorder, 5, patch(1.5, 0), np.empty((0, 2)), turn=1.0)
        self.run_frames(recorder, 5, patch(2.8, 0), np.empty((0, 2)), start=20)
        self.assertEqual(recorder.found, {})


class LayerTests(unittest.TestCase):
    def test_layer_matches_the_map_grid_and_leaves_out_cells_at_walls(self):
        pixels = np.full((60, 80), map_files.FREE, dtype=np.uint8)
        pixels[:, 70] = map_files.OCCUPIED       # wall at x = 1.5 m
        mask = low.layer(CHAIR + [[1.425, 0.0], [9.0, 9.0], [-2.0001, 0]], pixels, *PLACE)
        self.assertEqual(np.argwhere(mask).tolist(), [[28, 60], [29, 60]])
        np.testing.assert_allclose(sorted(low.layer_points(mask, *PLACE).tolist()), CHAIR)

    def test_file_round_trip_missing_and_wrong_size(self):
        path = Path(tempfile.mkdtemp()) / 'a.low.pgm'
        self.assertFalse(low.read_layer(path, (4, 5)).any())
        mask = np.zeros((4, 5), dtype=bool)
        mask[1, 2] = True
        low.write_layer(path, mask)
        self.assertTrue((low.read_layer(path, (4, 5)) == mask).all())
        with self.assertRaises(ValueError):
            low.read_layer(path, (5, 5))


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.maps = Path(tempfile.mkdtemp())
        self.service = service = Ros2LidarService(maps_directory=str(self.maps))
        service._directory = tempfile.TemporaryDirectory()
        self.addCleanup(service._directory.cleanup)
        service._alive = lambda name: True
        service._launch = Mock()

        def request(kind, **values):
            if kind == 'save_map':
                map_files.write_map(values['path'], np.full((60, 80), map_files.FREE, dtype=np.uint8),
                                    PLACE[0], (PLACE[1], PLACE[2], 0.0))
                return {'width': 80, 'height': 60}
            return {'ok': True}
        service._request = Mock(side_effect=request)

    def record(self, points):
        self.service.set_mode('mapping')
        (Path(self.service._directory.name) / 'recorded.json').write_text(json.dumps({'version': 7, 'points': points}))

    def nav_map(self):
        return map_files.read_map(Path(self.service._directory.name) / 'nav_map.yaml')['pixels']

    def test_mapping_records_with_the_depth_worker_and_navigation_does_not(self):
        self.record(CHAIR)
        commands = {call.args[0]: call.args[1] for call in self.service._launch.call_args_list}
        self.assertIn('--record', commands['depth'])
        self.assertEqual(self.service.status()['low_obstacles'], {'version': 7, 'cells': 2})
        self.service.save_map('room')
        self.service._launch.reset_mock()
        self.service.set_mode('navigation', 'room', auto_localize=False)
        commands = {call.args[0]: call.args[1] for call in self.service._launch.call_args_list}
        self.assertNotIn('--record', commands['depth'])

    def test_saved_layer_reaches_the_planner_but_not_the_localization_map(self):
        self.record(CHAIR)
        result = self.service.save_map('room')
        self.assertEqual((result['low_obstacle_cells'], result['warning']), (2, None))
        self.assertEqual(self.service.list_maps(), ['room'])
        self.service.set_mode('navigation', 'room', auto_localize=False)
        self.assertEqual((self.nav_map() == 0).sum(), 2)
        self.assertEqual((map_files.read_map(self.maps / 'room.yaml')['pixels'] == 0).sum(), 0)
        np.testing.assert_allclose(sorted(self.service.low_obstacle_points()['points']), CHAIR)
        known = low.read_layer(Path(self.service._directory.name) / 'low.pgm', (60, 80))
        self.assertEqual(known.sum(), 2)

    def test_goals_and_drawn_paths_respect_recorded_obstacles(self):
        self.record(CHAIR)
        self.service.save_map('room')
        self.service.set_mode('navigation', 'room', auto_localize=False)
        with self.assertRaisesRegex(Ros2LidarError, 'low obstacle'):
            self.service.send_goal(1.1, 0.0, 0.0)
        self.service.send_goal(0.0, 0.0, 0.0)
        self.service.map_pose = lambda age: {'x': -1.0, 'y': 0.0, 'yaw': 0.0}
        with self.assertRaises(PathError):
            self.service.plan_path([(1.4, 0.0)])
        self.service.plan_path([(0.4, 0.0)])

    def test_erasing_on_the_active_map_applies_at_once(self):
        self.record(CHAIR)
        self.service.save_map('room')
        self.service.set_mode('navigation', 'room', auto_localize=False)
        self.service._request.reset_mock()
        result = self.service.set_low_obstacles('room', np.zeros((60, 80), dtype=bool))
        self.assertEqual((result['active'], result['warning']), (True, None))
        self.assertEqual(self.service._request.call_args[0][0], 'reload_nav_map')
        self.assertEqual((self.nav_map() == 0).sum(), 0)
        self.assertEqual(self.service.low_obstacle_points()['points'], [])
        self.assertFalse((self.maps / 'room.low.pgm').exists())
        with self.assertRaises(Ros2LidarError):
            self.service.set_low_obstacles('room', np.zeros((5, 5), dtype=bool))

    def test_saving_again_without_the_camera_drops_the_old_layer(self):
        self.record(CHAIR)
        self.service.save_map('room')
        self.assertTrue((self.maps / 'room.low.pgm').exists())
        self.service.set_mode('mapping')
        self.assertEqual(self.service.save_map('room')['low_obstacle_cells'], 0)
        self.assertFalse((self.maps / 'room.low.pgm').exists())

    def test_damaged_recording_still_saves_the_lidar_map_and_says_so(self):
        self.record([[1.0, 'x']])
        result = self.service.save_map('room')
        self.assertIn('without low obstacles', result['warning'])
        self.assertEqual(result['maps'], ['room'])

    def test_save_as_copies_or_replaces_the_layer_and_delete_removes_it(self):
        self.record(CHAIR)
        self.service.save_map('room')
        self.service.set_mode('off')
        pixels = self.service.map_detail('room')['pixels']
        self.service.save_map_as('room', 'copy', pixels)
        self.service.save_map_as('room', 'empty', pixels, low=np.zeros((60, 80), dtype=bool))
        self.assertEqual(self.service.map_detail('copy')['low_obstacles'].sum(), 2)
        self.assertEqual(self.service.map_detail('empty')['low_obstacles'].sum(), 0)
        self.service.delete_map('copy')
        self.assertFalse((self.maps / 'copy.low.pgm').exists())
        self.assertEqual(self.service.map_detail('room')['low_obstacles'].sum(), 2)

    def test_api_round_trip(self):
        try:
            from fastapi import FastAPI
            from fastapi.testclient import TestClient
        except (ImportError, RuntimeError):
            self.skipTest('httpx is not installed')
        from backend.features.lidar_slam.router import router
        self.record(CHAIR)
        self.service.save_map('room')
        app = FastAPI()
        app.include_router(router)
        app.state.ros2_lidar = self.service
        client = TestClient(app)
        self.assertEqual(len(client.get('/api/robot/lidar/low-obstacles').json()['points']), 2)
        detail = client.get('/api/robot/lidar/maps/room').json()
        layer = np.frombuffer(base64.b64decode(detail['low_obstacles']), dtype=np.uint8).copy()
        self.assertEqual(((layer == 0).sum(), len(layer)), (2, 4800))
        layer[np.argmax(layer == 0)] = 254
        url = '/api/robot/lidar/maps/room/low-obstacles'
        sent = client.put(url, json={'low_obstacles': base64.b64encode(layer.tobytes()).decode()})
        self.assertEqual((sent.status_code, sent.json()['low_obstacle_cells']), (200, 1))
        self.assertEqual(client.put(url, json={'low_obstacles': 'AAAA'}).status_code, 409)
        self.assertEqual(client.put(url, json={'low_obstacles': '****'}).status_code, 422)
        copy = client.post('/api/robot/lidar/maps/room/save-as', json={
            'new_name': 'copy', 'pixels': detail['pixels'], 'low_obstacles': detail['low_obstacles']})
        self.assertEqual(copy.status_code, 200)
        self.assertEqual(self.service.map_detail('copy')['low_obstacles'].sum(), 2)


if __name__ == '__main__':
    unittest.main()

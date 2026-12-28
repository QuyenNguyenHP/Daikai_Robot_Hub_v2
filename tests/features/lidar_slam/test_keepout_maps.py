"""Keep-out zones and map editing. No ROS, no robot motion."""
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np

from backend.features.lidar_slam import keepout, lidar_gate, map_files
from backend.features.lidar_slam.service import Ros2LidarError, Ros2LidarService

SETTINGS = dict(lidar_gate.DEFAULT_SETTINGS)
ZONE = {'x0': 0.5, 'y0': -1.0, 'x1': 1.5, 'y1': 1.0}   # ahead of a robot at the origin facing +x


class KeepoutLogicTests(unittest.TestCase):
    def test_zones_are_normalized_and_validated(self):
        self.assertEqual(keepout.normalize_zones([{'x0': 2, 'y0': 3, 'x1': 1, 'y1': 1}]),
                         [{'x0': 1.0, 'y0': 1.0, 'x1': 2.0, 'y1': 3.0}])
        for bad in ([{'x0': 0, 'y0': 0, 'x1': 0.01, 'y1': 1}], [{'x0': 'a'}], [{'x0': 0, 'y0': 0, 'x1': 1e9, 'y1': 1}],
                    [{'x0': float('nan'), 'y0': 0, 'x1': 1, 'y1': 1}], 'zones'):
            with self.assertRaises(keepout.KeepoutError):
                keepout.normalize_zones(bad)

    def test_moving_into_a_zone_is_stopped_but_turning_and_backing_away_are_allowed(self):
        pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.assertEqual(keepout.apply((0.3, 0.0, 0.2), pose, [ZONE], SETTINGS), ((0.0, 0.0, 0.2), ['keep-out zone']))
        self.assertEqual(keepout.apply((-0.3, 0.0, 0.0), pose, [ZONE], SETTINGS)[0], (-0.3, 0.0, 0.0))
        self.assertEqual(keepout.apply((0.0, 0.0, 0.5), pose, [ZONE], SETTINGS)[0], (0.0, 0.0, 0.5))
        # Facing away (yaw 180°), forward means away from the zone.
        self.assertEqual(keepout.apply((0.3, 0.0, 0.0), dict(pose, yaw=3.14159), [ZONE], SETTINGS)[0], (0.3, 0.0, 0.0))

    def test_slow_command_still_sees_a_zone_just_ahead(self):
        pose = {'x': 0.1, 'y': 0.0, 'yaw': 0.0}   # body front at 0.3 m, zone at 0.5 m
        self.assertEqual(keepout.apply((0.05, 0.0, 0.0), pose, [ZONE], SETTINGS)[0], (0.0, 0.0, 0.0))

    def test_driving_alongside_a_zone_is_allowed(self):
        # Body side at y 1.2 m, zone edge at 1.0 m: parallel motion never goes deeper.
        self.assertEqual(keepout.apply((0.3, 0.0, 0.0), {'x': 0.0, 'y': 1.5, 'yaw': 0.0}, [ZONE], SETTINGS)[0],
                         (0.3, 0.0, 0.0))

    def test_planner_map_zone_is_grown_by_the_body_half_size(self):
        pixels = np.full((40, 40), map_files.FREE, dtype=np.uint8)
        out = keepout.compose(pixels, 0.05, 0.0, 0.0, [{'x0': 0.9, 'y0': 0.9, 'x1': 1.1, 'y1': 1.1}],
                              keepout.planner_grow(SETTINGS))
        walls = np.argwhere(out == 0)
        self.assertEqual((walls[:, 1].min(), walls[:, 1].max()), (10, 29))   # 0.9-0.4 .. 1.1+0.4 m

    def test_far_zone_does_not_limit(self):
        far = {'x0': 5.0, 'y0': -1.0, 'x1': 6.0, 'y1': 1.0}
        self.assertEqual(keepout.apply((0.3, 0.0, 0.0), {'x': 0, 'y': 0, 'yaw': 0}, [far], SETTINGS)[0], (0.3, 0.0, 0.0))

    def test_robot_inside_a_zone_may_leave_but_not_go_deeper(self):
        pose = {'x': 0.7, 'y': 0.0, 'yaw': 0.0}
        self.assertEqual(keepout.apply((0.3, 0.0, 0.0), pose, [ZONE], SETTINGS)[0], (0.0, 0.0, 0.0))
        self.assertEqual(keepout.apply((-0.3, 0.0, 0.0), pose, [ZONE], SETTINGS)[0], (-0.3, 0.0, 0.0))

    def test_compose_paints_zone_cells_as_walls(self):
        pixels = np.full((20, 40), map_files.FREE, dtype=np.uint8)   # 2 m x 1 m at 0.05 m, origin (0, 0)
        out = keepout.compose(pixels, 0.05, 0.0, 0.0, [{'x0': 0.5, 'y0': 0.25, 'x1': 1.0, 'y1': 0.5}])
        self.assertTrue((pixels == map_files.FREE).all())             # input untouched
        walls = np.argwhere(out == 0)
        self.assertEqual((walls[:, 1].min(), walls[:, 1].max()), (10, 19))   # x 0.5..1.0 m
        self.assertEqual((walls[:, 0].min(), walls[:, 0].max()), (10, 14))   # y 0.5..0.25 m, row 0 at the top


class MapFileTests(unittest.TestCase):
    def test_write_then_read_round_trip_snaps_to_three_values(self):
        directory = Path(tempfile.mkdtemp())
        pixels = np.array([[0, 50, 205], [180, 240, 254]], dtype=np.uint8)
        map_files.write_map(directory / 'a.yaml', pixels, 0.05, (-1.5, 2.0, 0.0))
        data = map_files.read_map(directory / 'a.yaml')
        self.assertEqual(data['pixels'].tolist(), [[0, 0, 205], [205, 254, 254]])
        self.assertEqual((data['resolution'], data['origin'][:2], data['width'], data['height']), (0.05, [-1.5, 2.0], 3, 2))


class ServiceZoneTests(unittest.TestCase):
    def service(self):
        maps = Path(tempfile.mkdtemp())
        pixels = np.full((60, 80), map_files.FREE, dtype=np.uint8)
        map_files.write_map(maps / 'room.yaml', pixels, 0.05, (-2.0, -1.5, 0.0))
        service = Ros2LidarService(maps_directory=str(maps))
        service._directory = tempfile.TemporaryDirectory()
        self.addCleanup(service._directory.cleanup)
        for name in ('requests', 'acks'):
            (Path(service._directory.name) / name).mkdir()
        service._alive = lambda name: True
        service._request = Mock(return_value={'ok': True})
        service._launch = Mock()
        service._armed = True
        return service

    def fresh(self, service, pose=(0.0, 0.0, 0.0), points=((3.0, 0.0),)):
        directory = Path(service._directory.name)
        now = time.monotonic()
        (directory / 'scan.json').write_text(json.dumps({'received_at': now, 'points': [list(p) for p in points]}))
        (directory / 'pose.json').write_text(json.dumps({'x': pose[0], 'y': pose[1], 'yaw': pose[2], 'updated_at': now}))
        (directory / 'depth.json').write_text(json.dumps(
            {'captured_at': now, 'calibrated': True, 'pose_ok': True, 'points': [],
             'floor_ahead': {'share': 1.0, 'clear': True}}))

    def test_navigation_launches_with_a_planner_map_that_contains_the_zones(self):
        service = self.service()
        service.set_zones('room', [ZONE])
        service.set_mode('navigation', 'room', auto_localize=False)
        command = service._launch.call_args[0][1]
        nav_arg = next(a for a in command if a.startswith('nav_map:='))
        nav = map_files.read_map(nav_arg.split(':=', 1)[1])
        clean = map_files.read_map(service.map_path('room'))
        self.assertGreater((nav['pixels'] == 0).sum(), 0)
        self.assertEqual((clean['pixels'] == 0).sum(), 0)          # amcl's map stays clean
        self.assertIn('map:=%s' % service.map_path('room'), command)
        self.assertEqual(service.status()['zones'], [ZONE])

    def test_gate_stops_motion_into_zone_and_on_stale_pose(self):
        service = self.service()
        service.set_zones('room', [ZONE])
        service.set_mode('navigation', 'room', auto_localize=False)
        self.fresh(service)
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.1)), (0.0, 0.0, 0.1))
        self.assertIn('keep-out zone', service.status()['gate']['last']['blocked'])
        self.assertEqual(service.autonomous_gate((-0.2, 0.0, 0.0)), (-0.2, 0.0, 0.0))
        # Zones are enforced even with the lidar corridors disabled.
        service.set_gate_settings({'enabled': False})
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.0)), (0.0, 0.0, 0.0))
        (Path(service._directory.name) / 'pose.json').write_text(json.dumps(
            {'x': 0, 'y': 0, 'yaw': 0, 'updated_at': time.monotonic() - 5}))
        self.assertEqual(service.autonomous_gate((-0.2, 0.0, 0.3)), (0.0, 0.0, 0.3))

    def test_new_pose_and_replaced_scan_with_same_file_timestamp(self):
        service = self.service()
        self.fresh(service)
        directory = Path(service._directory.name)
        pose, scan = directory / 'pose.json', directory / 'scan.json'
        stamp = 1600000000
        for path in (pose, scan):
            os.utime(path, (stamp, stamp))
        self.assertIsNotNone(service.map_pose(1.0))
        self.assertEqual(service.scan()[0]['points'], [[3.0, 0.0]])
        payload = json.loads(pose.read_text())
        payload['updated_at'] -= 5.0
        pose.write_text(json.dumps(payload))
        os.utime(pose, (stamp, stamp))
        self.assertIsNone(service.map_pose(1.0))
        replacement = directory / 'scan.tmp'
        replacement.write_text(scan.read_text().replace('3.0, 0.0', '0.1, 0.0'))
        os.utime(replacement, (stamp, stamp))
        replacement.replace(scan)
        self.assertEqual(service.scan()[0]['points'], [[0.1, 0.0]])

    def test_zones_do_not_apply_outside_navigation_mode(self):
        service = self.service()
        service.set_zones('room', [ZONE])
        self.fresh(service)
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.0)), (0.3, 0.0, 0.0))

    def test_goal_inside_a_zone_is_refused(self):
        service = self.service()
        service.set_zones('room', [ZONE])
        service.set_mode('navigation', 'room', auto_localize=False)
        service._request.reset_mock()
        with self.assertRaises(Ros2LidarError):
            service.send_goal(1.0, 0.0, 0.0)
        service._request.assert_not_called()
        service.send_goal(-1.0, 0.0, 0.0)
        service._request.assert_called_once()

    def test_saving_zones_on_the_active_map_applies_them_and_reloads_the_planner_map(self):
        service = self.service()
        service.set_mode('navigation', 'room', auto_localize=False)
        service._request.reset_mock()
        result = service.set_zones('room', [ZONE])
        self.assertTrue(result['active'])
        self.assertIsNone(result['warning'])
        self.assertEqual(service._zones, [ZONE])
        kind = service._request.call_args[0][0]
        self.assertEqual(kind, 'reload_nav_map')
        self.assertEqual(json.loads(service.zones_path('room').read_text())['zones'], [ZONE])

    def test_save_as_writes_a_new_map_and_never_overwrites(self):
        service = self.service()
        service.set_zones('room', [ZONE])
        detail = service.map_detail('room')
        edited = detail['pixels'].copy()
        edited[10:12, 10:30] = 0
        service.save_map_as('room', 'room_clean', edited)
        self.assertEqual((map_files.read_map(service.map_path('room_clean'))['pixels'] == 0).sum(), 40)
        self.assertEqual((service.map_detail('room')['pixels'] == 0).sum(), 0)       # source unchanged
        self.assertEqual(service.load_zones('room_clean'), [ZONE])                     # zones copied
        with self.assertRaises(Ros2LidarError):
            service.save_map_as('room', 'room_clean', edited)
        with self.assertRaises(Ros2LidarError):
            service.save_map_as('room', 'small', edited[:5])

    def test_delete_refuses_the_active_map(self):
        service = self.service()
        service.save_map_as('room', 'other', service.map_detail('room')['pixels'], [ZONE])
        service.set_mode('navigation', 'room', auto_localize=False)
        with self.assertRaises(Ros2LidarError):
            service.delete_map('room')
        service.delete_map('other')
        self.assertEqual(service.list_maps(), ['room'])
        self.assertFalse(service.zones_path('other').exists())
        self.assertFalse((service.maps_directory / 'other.pgm').exists())


class LaunchFileTests(unittest.TestCase):
    def test_planner_reads_nav_map_and_amcl_the_clean_map(self):
        launch = Path('backend/features/lidar_slam/launch/navigation.launch.py').read_text()
        self.assertIn("name='nav_map_server'", launch)
        self.assertIn("'topic_name': 'nav_map'", launch)
        self.assertIn("['map_server', 'nav_map_server', 'amcl']", launch)
        import yaml
        config = yaml.safe_load(Path('backend/features/lidar_slam/launch/config/nav2.yaml').read_text())
        global_costmap = config['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(global_costmap['map_topic'], '/nav_map')
        self.assertEqual(global_costmap['static_layer']['map_topic'], '/nav_map')
        self.assertNotIn('map_topic', config['amcl']['ros__parameters'])
        # amcl recovery segfaults on Foxy (uniformPoseGenerator): keep it off.
        self.assertEqual(config['amcl']['ros__parameters']['recovery_alpha_fast'], 0.0)
        self.assertEqual(config['amcl']['ros__parameters']['recovery_alpha_slow'], 0.0)


if __name__ == '__main__':
    unittest.main()

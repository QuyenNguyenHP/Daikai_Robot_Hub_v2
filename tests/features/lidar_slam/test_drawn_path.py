"""Drawn paths: planning, FollowPath bookkeeping and API. No ROS, no robot motion."""
import json
import math
import tempfile
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from unittest.mock import Mock

import numpy as np

from backend.features.lidar_slam import drawn_path, lidar_gate, map_files
from backend.features.lidar_slam.drawn_path import PathError
from backend.features.lidar_slam.navigation import NavigationError, RobotNavigationService
from backend.features.lidar_slam.path_follower import PathFollower
from backend.features.lidar_slam.service import Ros2LidarService

RES = 0.05
CLEARANCE = drawn_path.body_clearance(lidar_gate.DEFAULT_SETTINGS)


def room():
    """10 x 10 m free room with walls around it, origin at the lower left corner."""
    pixels = np.full((200, 200), map_files.FREE, dtype=np.uint8)
    pixels[[0, -1], :] = pixels[:, [0, -1]] = map_files.OCCUPIED
    return pixels


def paint(pixels, x0, y0, x1, y1, value=map_files.OCCUPIED):
    pixels[200 - round(y1 / RES):200 - round(y0 / RES), round(x0 / RES):round(x1 / RES)] = value
    return pixels


def build(points, start=(2.0, 2.0), yaw=None, pixels=None):
    return drawn_path.build(start, points, yaw, room() if pixels is None else pixels, RES, 0.0, 0.0, CLEARANCE)


class BuildTests(unittest.TestCase):
    def test_straight_path_is_dense_and_faces_along_the_line(self):
        path = build([(5.0, 2.0)])
        poses = np.array(path['poses'])
        self.assertEqual(path['length_m'], 3.0)
        self.assertLessEqual(np.hypot(*np.diff(poses[:, :2], axis=0).T).max(), 0.052)
        np.testing.assert_allclose(poses[[0, -1]], [[2, 2, 0], [5, 2, 0]], atol=1e-6)
        self.assertEqual(build([(5.0, 2.0)], yaw=1.5)['poses'][-1][2], 1.5)

    def test_corners_are_rounded_in_both_directions(self):
        for y in (6.0, 2.0):
            with self.subTest(y=y):
                path = build([(5.0, 4.0), (5.0, y)], start=(2.0, 4.0))
                poses = np.array(path['poses'])
                self.assertEqual(path['sharp_corners'], [])
                turns = np.diff(np.unwrap(poses[:, 2]))
                self.assertLess(np.abs(turns).max(), 0.1)
                self.assertAlmostEqual(turns.sum(), math.copysign(math.pi / 2, y - 4.0), places=2)
                # The rounding stays close to the drawn corner.
                self.assertLess(np.hypot(poses[:, 0] - 5, poses[:, 1] - 4).min(), 0.4)

    def test_tight_corner_is_reported(self):
        path = build([(2.6, 2.0), (2.6, 2.6)])
        self.assertEqual(path['sharp_corners'], [[2.6, 2.0, 90]])

    def test_corner_keeps_away_from_a_wall_on_its_inside(self):
        # The full rounding would cut too close to this post; a smaller one fits.
        pixels = paint(room(), 4.45, 4.35, 4.5, 4.4)
        points, start = [(5.0, 3.9), (5.0, 7.0)], (2.0, 3.9)

        def nearest(path):
            poses = np.array(path['poses'])
            return np.hypot(poses[:, 0] - 4.475, poses[:, 1] - 4.375).min()
        self.assertLess(nearest(build(points, start)), CLEARANCE)
        self.assertGreaterEqual(nearest(build(points, start, pixels=pixels)), CLEARANCE)

    def assert_refused(self, text, *args, **kwargs):
        with self.assertRaises(PathError) as caught:
            build(*args, **kwargs)
        self.assertIn(text, str(caught.exception))
        return caught.exception.at

    def test_walls_clearance_and_unmapped_areas_are_refused(self):
        wall = paint(room(), 4.0, 0.0, 4.1, 5.0)
        at = self.assert_refused('crosses a wall', [(6.0, 2.0)], pixels=wall)
        self.assertAlmostEqual(at[0], 4.0, delta=0.1)
        self.assert_refused('closer than', [(3.8, 5.3), (6.0, 5.3)], pixels=wall)
        build([(3.0, 5.9), (6.0, 5.9)], pixels=wall)
        self.assert_refused('not mapped', [(6.0, 2.0)], pixels=paint(room(), 4, 1, 5, 3, map_files.UNKNOWN))
        self.assert_refused('not mapped', [(12.0, 5.0)], pixels=np.full((200, 200), map_files.FREE, dtype=np.uint8))

    def test_robot_may_leave_a_wall_but_not_follow_it(self):
        build([(0.35, 2.0), (3.0, 2.0)], start=(0.35, 2.0))
        self.assert_refused('closer than', [(0.35, 5.0)], start=(0.35, 2.0))

    def test_paths_that_return_near_themselves_are_refused(self):
        for points in ([(6, 2), (6, 5), (4, 5), (4, 1)], [(6, 2), (2.1, 2)], [(6, 2), (6, 6), (2, 6), (2, 2.1)]):
            with self.subTest(points=points):
                self.assert_refused('itself', points)

    def test_length_and_point_limits(self):
        self.assert_refused('shorter', [(2.1, 2.0)])
        self.assert_refused('1 to', [])
        self.assert_refused('1 to', [(3, 3)] * 51)
        self.assert_refused('finite', [(float('nan'), 3)])


class Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result = Future()
        self.cancel_goal_async = Mock()

    def get_result_async(self):
        return self.result

    def end(self, state):
        self.result.set_result(Mock(status=state))


class FollowerTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.reports = []

        def send():
            self.sent.append(Future())
            return self.sent[-1]
        self.follower = PathFollower(send, lambda state, text: self.reports.append(state), str)

    def accept(self, **kwargs):
        handle = Handle(**kwargs)
        self.sent[-1].set_result(handle)
        return handle

    def test_update_replaces_the_goal_and_its_abort_is_ignored(self):
        for abort_first in (True, False):
            with self.subTest(abort_first=abort_first):
                self.setUp()
                self.follower.submit()
                first = self.accept()
                self.follower.submit()
                if abort_first:
                    first.end('ABORTED')
                second = self.accept()
                if not abort_first:
                    first.end('ABORTED')
                self.assertEqual(self.reports[-1], 'ACTIVE')
                second.end('SUCCEEDED')
                self.assertEqual(self.reports[-1], 'SUCCEEDED')

    def test_real_abort_and_rejections_end_the_path(self):
        self.follower.submit()
        self.accept().end('ABORTED')
        self.assertEqual(self.reports[-1], 'ABORTED')
        self.assertFalse(self.follower.submit())       # never sent again by itself
        self.setUp()
        self.follower.submit()
        self.accept(accepted=False)
        self.assertEqual(self.reports, ['REJECTED'])

    def test_refused_update_keeps_the_running_goal(self):
        self.follower.submit()
        self.accept()
        self.follower.submit()
        self.accept(accepted=False)
        self.assertTrue(self.follower.active)
        self.assertEqual(self.reports, ['ACTIVE'])

    def test_nothing_keeps_running_after_cancel_or_success(self):
        self.follower.submit()
        first = self.accept()
        self.follower.submit()
        self.follower.cancel()
        first.cancel_goal_async.assert_called_once()
        self.accept().cancel_goal_async.assert_called_once()    # accepted after the cancel
        self.setUp()
        self.follower.submit()
        first = self.accept()
        self.follower.submit()
        first.end('SUCCEEDED')                                  # just before the update arrives
        self.accept().cancel_goal_async.assert_called_once()
        self.assertEqual(self.reports[-1], 'SUCCEEDED')


class ServiceTests(unittest.TestCase):
    def service(self, zones=()):
        maps = tempfile.TemporaryDirectory()
        self.addCleanup(maps.cleanup)
        map_files.write_map(Path(maps.name) / 'room.yaml', room(), RES, (0.0, 0.0, 0.0))
        service = Ros2LidarService(maps_directory=maps.name)
        service._directory = tempfile.TemporaryDirectory()
        self.addCleanup(service._directory.cleanup)
        service._mode, service._map_name, service._zones = 'navigation', 'room', list(zones)
        service._request = Mock(return_value={'ok': True})
        (Path(service._directory.name) / 'pose.json').write_text(
            json.dumps({'x': 2.0, 'y': 2.0, 'yaw': 0.0, 'updated_at': time.monotonic()}))
        return service

    def test_path_is_sent_once_and_keepout_zones_refuse_it(self):
        service = self.service()
        path = service.send_path([(6.0, 2.0)], 1.0)
        service._request.assert_called_once_with('path', poses=path['poses'])
        self.assertEqual(path['poses'][-1], [6.0, 2.0, 1.0])
        blocked = self.service([{'x0': 4, 'y0': 1, 'x1': 5, 'y1': 3}])
        with self.assertRaises(PathError):
            blocked.send_path([(6.0, 2.0)])
        blocked._request.assert_not_called()

    def navigation(self, lidar):
        lidar.status.return_value = {'mode': 'navigation', 'running': True, 'pose': {'age_s': 0.1},
                                     'gate': {'fresh': True, 'enabled': True},
                                     'depth': {'ready': True, 'reason': None}}
        return RobotNavigationService(lidar, Mock(network_interface='test'))

    def test_session_uses_the_path_and_not_a_goal(self):
        lidar = Mock()
        lidar.send_path.return_value = {'poses': [[2, 2, 0], [6, 2, 0.5]]}
        lidar.navigation.return_value = {'state': 'SUCCEEDED'}
        navigation = self.navigation(lidar)
        status = navigation.start_path([(6.0, 2.0)], 0.5)
        self.assertTrue(status['lease_token'])
        navigation._thread.join(2)
        lidar.send_goal.assert_not_called()
        self.assertEqual(navigation.trace()['goal'], [6, 2, 0.5])
        self.assertEqual(navigation.trace()['path'][-1], [6, 2])

    def test_refused_path_starts_nothing(self):
        lidar = Mock()
        lidar.send_path.side_effect = PathError('The path crosses a wall, recorded obstacle or keep-out zone.')
        navigation = self.navigation(lidar)
        with self.assertRaisesRegex(NavigationError, 'wall'):
            navigation.start_path([(6.0, 2.0)])
        navigation.controller.stream_velocity.assert_not_called()

    def test_api_check_and_start(self):
        from fastapi import FastAPI
        from fastapi.testclient import TestClient
        from backend.features.lidar_slam.router import router
        app = FastAPI()
        app.include_router(router)
        app.state.ros2_lidar = self.service()
        client = TestClient(app)
        url = '/api/robot/navigation/path/check'
        self.assertTrue(client.post(url, json={'points': [{'x': 6, 'y': 2}]}).json()['ok'])
        refused = client.post(url, json={'points': [{'x': 9.9, 'y': 2}]}).json()
        self.assertFalse(refused['ok'])
        self.assertEqual(len(refused['at']), 2)
        self.assertEqual(client.post(url, json={'points': []}).status_code, 422)
        app.state.ros2_lidar._request.assert_not_called()       # a check sends nothing

        idle = Mock(**{'status.return_value': {'running': False}})
        app.state.robot_teleoperation = idle
        app.state.robot_control = Mock(**{'status.return_value': {'busy': False, 'polishing_active': False}})
        app.state.robot_development = Mock(switcher=None)
        app.state.robot_navigation = Mock(**{'status.return_value': {'running': False},
                                             'start_path.return_value': {'lease_token': 'x'}})
        url = '/api/robot/navigation/path/start'
        body = {'points': [{'x': 6, 'y': 2}], 'max_linear': 0.4, 'max_turn': 0.9}
        self.assertEqual(client.post(url, json=body).status_code, 200)
        app.state.robot_navigation.start_path.assert_called_once_with([(6.0, 2.0)], None, max_linear=0.4, max_turn=0.9)
        app.state.robot_control.status.return_value = {'busy': True}
        self.assertEqual(client.post(url, json=body).status_code, 409)
        self.assertEqual(client.post(url, json=dict(body, max_turn=2)).status_code, 422)


if __name__ == '__main__':
    unittest.main()

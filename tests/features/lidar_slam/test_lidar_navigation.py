"""Lidar gate, navigation session and ROS2 lidar service checks. No ROS, no robot motion."""
import math
import json
import re
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from backend.features.lidar_slam import lidar_gate, map_files
from backend.features.lidar_slam.drawn_path import PathError
from backend.features.lidar_slam.navigation import (
    ZERO,
    NavigationError,
    TurnControl,
    WaitLimit,
    RobotNavigationService,
    command_from,
)
from backend.features.lidar_slam.service import Ros2LidarError, Ros2LidarService
from backend.shared.control.service import RobotControlError, RobotControlService

SETTINGS = dict(lidar_gate.DEFAULT_SETTINGS)


def wall(x_from, x_to, y, step=0.01):
    return [(x_from + i * step, y) for i in range(int((x_to - x_from) / step) + 1)]


class GateTests(unittest.TestCase):
    def test_obstacle_ahead_blocks_forward_only(self):
        points = [(0.20 + 0.15, y / 100) for y in range(-10, 11)]   # 0.15 m beyond the footprint
        directions = lidar_gate.evaluate(points, SETTINGS)
        self.assertTrue(directions['front']['blocked'])
        self.assertFalse(directions['rear']['blocked'])
        self.assertEqual(lidar_gate.apply((0.3, 0.0, 0.5), directions), ((0.0, 0.0, 0.5), ['front']))
        self.assertEqual(lidar_gate.apply((-0.2, 0.0, 0.0), directions)[0], (-0.2, 0.0, 0.0))

    def test_single_noise_point_does_not_block(self):
        directions = lidar_gate.evaluate([(0.5, 0.0), (0.5, 0.0)], SETTINGS)
        self.assertFalse(directions['front']['blocked'])

    def test_points_beyond_stop_distance_or_corridor_do_not_block(self):
        far = [(0.20 + 0.9, y / 100) for y in range(-10, 11)]
        aside = [(0.6, 0.30 + 0.10 + 0.2 + i / 100) for i in range(10)]   # outside corridor width
        directions = lidar_gate.evaluate(far + aside, SETTINGS)
        self.assertFalse(directions['front']['blocked'])
        self.assertAlmostEqual(directions['front']['nearest_m'], 0.9, places=3)

    def test_self_hits_inside_footprint_are_ignored(self):
        own_arms = [(0.1, y / 100) for y in range(-25, 26)]
        directions = lidar_gate.evaluate(own_arms, SETTINGS)
        self.assertFalse(any(d['blocked'] for d in directions.values()))

    def test_side_and_rear_corridors(self):
        left = [(x / 100, 0.30 + 0.15) for x in range(-15, 16)]
        directions = lidar_gate.evaluate(left, SETTINGS)
        self.assertTrue(directions['left']['blocked'])
        self.assertEqual(lidar_gate.apply((0.0, 0.2, 0.0), directions)[0], (0.0, 0.0, 0.0))
        self.assertEqual(lidar_gate.apply((0.0, -0.2, 0.0), directions)[0], (0.0, -0.2, 0.0))

    def test_settings_validation(self):
        with self.assertRaises(ValueError):
            lidar_gate.validate_settings({'front_stop_m': 0.05})
        with self.assertRaises(ValueError):
            lidar_gate.validate_settings({'unknown': 1})
        with self.assertRaises(ValueError):
            lidar_gate.validate_settings({'enabled': 1})
        self.assertEqual(lidar_gate.validate_settings({'min_points': 5.0})['min_points'], 5)


class ServiceGateTests(unittest.TestCase):
    def service_with_scan(self, points, age=0.0, running=True):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        service._directory = tempfile.TemporaryDirectory()
        self.addCleanup(service._directory.cleanup)
        (Path(service._directory.name) / 'scan.json').write_text(json.dumps(
            {'received_at': time.monotonic() - age, 'points': points}))
        service._armed = True
        service._alive = lambda name: running
        return service

    def test_disarmed_gate_passes_through(self):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.0)), (0.3, 0.0, 0.0))

    def test_armed_gate_stops_on_stale_scan_or_dead_driver(self):
        clear = [(3.0, 0.0)]
        self.assertEqual(self.service_with_scan(clear, age=1.0).autonomous_gate((0.3, 0.0, 0.4)), ZERO)
        self.assertEqual(self.service_with_scan(clear, running=False).autonomous_gate((0.3, 0.0, 0.4)), ZERO)
        self.assertEqual(self.service_with_scan(clear).autonomous_gate((0.3, 0.0, 0.4)), (0.3, 0.0, 0.4))

    def test_armed_gate_blocks_forward_into_obstacle(self):
        service = self.service_with_scan([(0.35, y / 100) for y in range(-5, 6)])
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.4)), (0.0, 0.0, 0.4))
        self.assertEqual(service.status()['gate']['last']['blocked'], ['front'])

    def navigating(self, **frame):
        service = self.service_with_scan([(3.0, 0.0)])
        service._mode = 'navigation'
        payload = {'captured_at': time.monotonic(), 'calibrated': True, 'pose_ok': True, 'blind': False, 'points': [],
                   'floor_ahead': {'share': 1.0, 'clear': True}}
        payload.update(frame)
        (Path(service._directory.name) / 'depth.json').write_text(json.dumps(payload))
        return service

    def test_low_obstacle_seen_only_by_the_d415_blocks_forward(self):
        service = self.navigating(points=[[0.6, 0.0], [0.6, 0.05]])
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.4)), (0.0, 0.0, 0.4))
        self.assertEqual(service.last_gate()['blocked'], ['front (D415)'])
        self.assertTrue(service.front_blocked())
        clear = self.navigating(points=[[2.0, 0.0], [2.0, 0.05]])
        self.assertEqual(clear.autonomous_gate((0.3, 0.0, 0.4)), (0.3, 0.0, 0.4))
        self.assertFalse(clear.front_blocked())

    def test_driving_ahead_needs_free_floor_but_turning_does_not(self):
        for floor in ({'share': 0.3, 'clear': False}, None, {}):
            service = self.navigating(floor_ahead=floor)
            self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.4)), (0.0, 0.0, 0.4))
            self.assertEqual(service.last_gate()['blocked'], ['D415 sees no free floor ahead'])
            self.assertTrue(service.front_blocked())
            self.assertEqual(service.front_problem(), 'D415 sees no free floor ahead')
            self.assertEqual(service.autonomous_gate((-0.2, 0.0, 0.0)), (-0.2, 0.0, 0.0))

    def test_lidar_stops_at_20_cm_and_slows_down_within_50_cm(self):
        def ahead(distance):
            service = self.service_with_scan([(0.20 + distance, y / 100) for y in range(-5, 6)])
            return service.autonomous_gate((0.4, 0.0, 0.3))
        self.assertEqual(ahead(0.19), (0.0, 0.0, 0.3))
        self.assertEqual(ahead(0.25), (0.2, 0.0, 0.3))
        self.assertEqual(ahead(0.49), (0.2, 0.0, 0.3))
        self.assertEqual(ahead(0.55), (0.4, 0.0, 0.3))

    # D415 cells where the robot stood waiting on 2026-12-28, 17:19: a gap of 0.65 m.
    GAP = [[0.355, 0.324], [0.405, 0.321], [0.425, 0.325], [0.455, 0.319], [0.458, 0.369],
           [0.618, -0.342], [0.668, -0.344], [0.675, -0.325], [0.718, -0.347]]

    def test_gap_a_little_wider_than_the_body_is_passed_slowly(self):
        service = self.navigating(points=self.GAP, view={'floor_visible_from_m': 0.52})
        self.assertEqual(service.autonomous_gate((0.4, 0.0, 0.1)), (0.2, 0.0, 0.1))
        self.assertFalse(service.front_blocked())
        self.assertIsNone(service.front_problem())
        self.assertEqual(service.status()['depth']['obstacle'],
                         '0.15 m ahead, 0.32 m left of the centre, below the camera view')

    def test_obstacle_in_the_body_width_still_stops_and_is_described(self):
        service = self.navigating(points=self.GAP + [[0.60, -0.28], [0.60, -0.23]], view={'floor_visible_from_m': 0.52})
        self.assertEqual(service.autonomous_gate((0.4, 0.0, 0.1)), (0.0, 0.0, 0.1))
        self.assertEqual(service.front_problem(), 'D415 sees an obstacle 0.40 m ahead, 0.28 m right of the centre')

    def test_unusable_depth_stops_navigation(self):
        for frame in ({'captured_at': time.monotonic() - 2}, {'captured_at': 0}, {'calibrated': False},
                      {'pose_ok': False}, {'points': None}, {'error': 'x'}):
            with self.subTest(frame=frame):
                self.assertEqual(self.navigating(**frame).autonomous_gate((0.3, 0.0, 0.4)), ZERO)

    def test_covered_camera_allows_turning_only(self):
        self.assertEqual(self.navigating(blind=True).autonomous_gate((0.3, 0.0, 0.4)), (0.0, 0.0, 0.4))

    def test_disabled_gate_passes_through_when_armed(self):
        service = self.service_with_scan([], age=5.0)
        service.set_gate_settings({'enabled': False})
        self.assertEqual(service.autonomous_gate((0.3, 0.0, 0.0)), (0.3, 0.0, 0.0))

    def test_map_names_are_validated(self):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        for name in ('../etc', 'a b', '', 'x' * 41):
            with self.assertRaises(Ros2LidarError):
                service.map_path(name)
        self.assertEqual(service.map_path('office_1').name, 'office_1.yaml')

    def test_launch_commands_use_ros2_launch_files_and_explicit_floats(self):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        command = service._ros2_launch('navigation.launch.py', map='/m.yaml', initial_x=repr(float(1)))
        self.assertIn('launch', command)
        self.assertTrue(command[command.index('launch') + 1].endswith('backend/features/lidar_slam/launch/navigation.launch.py'))
        self.assertIn('initial_x:=1.0', command)
        for name in ('lidar.launch.py', 'mapping.launch.py', 'navigation.launch.py',
                     'config/nav2.yaml', 'config/slam_toolbox.yaml', 'config/navigate_no_spin.xml'):
            self.assertTrue((Path('backend/features/lidar_slam/launch') / name).is_file(), name)

    def test_lidar_environment_adds_workspace_overlay(self):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        with patch('backend.features.lidar_slam.service.ros_environment', return_value={'ROS_DOMAIN_ID': '42'}) as build:
            env = service._environment()
        build.assert_called_once_with(overlays=(service.workspace,))
        self.assertEqual(env['ROS_DOMAIN_ID'], '42')

    def test_self_filter_box_defaults_to_footprint_plus_margin(self):
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        with patch.dict('os.environ', {'R1_LIDAR_SELF_BOX': ''}):
            self.assertEqual(service.self_filter_box(), (0.23, 0.23, 0.33))
        with patch.dict('os.environ', {'R1_LIDAR_SELF_BOX': '0.4,0.2,0.45'}):
            self.assertEqual(service.self_filter_box(), (0.4, 0.2, 0.45))
        with patch.dict('os.environ', {'R1_LIDAR_SELF_BOX': 'bad'}):
            self.assertEqual(len(service.self_filter_box()), 3)


class LocalizeCase(unittest.TestCase):
    """Shared fixtures: a navigation service with a fake matcher."""

    def service(self):
        maps = tempfile.mkdtemp()
        map_files.write_map(Path(maps) / 'room.yaml', np.full((20, 20), map_files.FREE, dtype=np.uint8),
                            0.05, (0.0, 0.0, 0.0))
        service = Ros2LidarService(maps_directory=maps)
        service._directory = tempfile.TemporaryDirectory()
        self.addCleanup(service._directory.cleanup)
        for name in ('requests', 'acks'):
            (Path(service._directory.name) / name).mkdir()
        service._alive = lambda name: True
        service._request = Mock(return_value={'ok': True})
        service._launch = Mock()
        service._match_and_set = Mock(return_value={'x': 1.0, 'y': -0.5, 'yaw': 3.0, 'ok': True,
                                                    'mean_m': 0.05, 'inliers': 0.9})
        return service

    def amcl_ready(self, service):
        directory = Path(service._directory.name)
        (directory / 'scan.json').write_text(json.dumps({'received_at': time.monotonic(), 'points': [[1, 0]]}))
        (directory / 'pose.json').write_text(json.dumps({'x': 0, 'y': 0, 'yaw': 0, 'updated_at': time.monotonic()}))

    def wait_for(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            time.sleep(0.02)
        return predicate()


class AutoLocalizeOnLoadTests(LocalizeCase):
    """Loading a map localizes once, as soon as amcl reports a pose."""

    def test_loading_a_map_localizes_once_when_amcl_is_ready(self):
        service = self.service()
        service.set_mode('navigation', 'room')
        self.assertEqual(service.status()['localization']['state'], 'waiting')
        self.assertTrue(service.localizing())
        time.sleep(0.4)
        service._match_and_set.assert_not_called()  # no pose from amcl yet
        self.amcl_ready(service)
        self.assertTrue(self.wait_for(lambda: (service._localization or {}).get('state') == 'ok'))
        self.assertEqual(service._match_and_set.call_count, 1)
        state = service.status()['localization']
        self.assertTrue(state['auto'])
        self.assertEqual((state['x'], state['map_name']), (1.0, 'room'))
        self.assertFalse(service.localizing())

    def test_poor_fit_is_reported_without_retry(self):
        service = self.service()
        service._match_and_set.side_effect = Ros2LidarError('Scan does not fit the map well enough.')
        service.set_mode('navigation', 'room')
        self.amcl_ready(service)
        self.assertTrue(self.wait_for(lambda: (service._localization or {}).get('state') == 'failed'))
        time.sleep(0.4)
        self.assertEqual(service._match_and_set.call_count, 1)
        self.assertIn('fit', service.status()['localization']['reason'])

    def test_mode_change_before_amcl_is_ready_skips_localization(self):
        service = self.service()
        service.set_mode('navigation', 'room')
        service.set_mode('off')
        self.amcl_ready(service)
        time.sleep(0.5)
        service._match_and_set.assert_not_called()
        self.assertIsNone(service.status()['localization'])

    def test_auto_localize_can_be_turned_off(self):
        service = self.service()
        service.set_mode('navigation', 'room', auto_localize=False)
        self.amcl_ready(service)
        time.sleep(0.4)
        service._match_and_set.assert_not_called()
        self.assertIsNone(service.status()['localization'])


class LocalizeAfterStopTests(LocalizeCase):
    def ready_service(self):
        service = self.service()
        service.STOP_SETTLE_S = 0.2
        service.set_mode('navigation', 'room', auto_localize=False)
        self.amcl_ready(service)
        return service

    def test_reached_goal_localizes_once_after_settling(self):
        service = self.ready_service()
        service.localize_after_stop()
        self.assertTrue(service.localizing())      # blocks a new goal at once
        self.assertTrue(service.status()['localization']['after_stop'])
        service._match_and_set.assert_not_called()
        self.assertTrue(self.wait_for(lambda: (service._localization or {}).get('state') == 'ok'))
        self.assertEqual(service._match_and_set.call_count, 1)

    def test_mode_change_while_settling_skips_localization(self):
        service = self.ready_service()
        service.localize_after_stop()
        service.set_mode('off')
        time.sleep(0.5)
        service._match_and_set.assert_not_called()


class NodeCrashTests(unittest.TestCase):
    """A crashed Nav2 node (e.g. amcl segfault) is reported and ends navigation."""

    def run_launch(self, line):
        import sys
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        service.python = sys.executable
        service._environment = lambda: None
        service._launch('slam', [sys.executable, '-c', 'import time; print(%r, flush=True); time.sleep(2)' % line])
        self.addCleanup(service._terminate, 'slam')
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not any(line[:20] in l for l in service._logs):
            time.sleep(0.02)
        service._mode = 'navigation'
        service._alive = lambda name: True
        return service

    def test_segfault_is_reported_and_stops_navigation(self):
        service = self.run_launch('[ERROR] [amcl-3]: process has died [pid 16229, exit code -11, cmd amcl]')
        self.assertEqual(service._node_crash['node'], 'amcl-3')
        self.assertEqual(service._node_crash['exit_code'], -11)
        self.assertFalse(service.navigation_active())
        self.assertIn('amcl-3 crashed', service.status()['error'])

    def test_normal_stop_is_not_a_crash(self):
        service = self.run_launch('[ERROR] [amcl-3]: process has died [pid 16229, exit code -2, cmd amcl]')
        self.assertIsNone(service._node_crash)
        self.assertTrue(service.navigation_active())


class MountTests(unittest.TestCase):
    def test_default_yaw_turns_lidar_right_side_into_robot_front(self):
        import math
        if 'R1_LIDAR_YAW' in __import__('os').environ:
            self.skipTest('R1_LIDAR_YAW overrides the default')
        # Same transform as ros2_lidar_worker.self_filter_mask (unflipped mount).
        to_base = lambda r, a, yaw: (r * math.cos(a + yaw), r * math.sin(a + yaw))
        service = Ros2LidarService(maps_directory=tempfile.mkdtemp())
        yaw = service.mount['yaw']
        self.assertAlmostEqual(yaw, math.pi / 2)
        # A return at the lidar's -90° (its right) is straight ahead of the robot,
        # and one at the lidar's 0° is on the robot's left.
        front = to_base(1.0, -math.pi / 2, yaw)
        left = to_base(1.0, 0.0, yaw)
        self.assertAlmostEqual(front[0], 1.0); self.assertAlmostEqual(front[1], 0.0)
        self.assertAlmostEqual(left[0], 0.0); self.assertAlmostEqual(left[1], 1.0)


class StreamGateTests(unittest.TestCase):
    def stream(self, gate, targets):
        service = RobotControlService(network_interface='test')
        service.autonomous_gate = gate
        client = Mock()
        client.SetVelocity.return_value = 0
        event = threading.Event()
        clock = [0.0]
        event.wait = lambda delay: clock.__setitem__(0, clock[0] + delay)
        values = iter(targets)
        with patch.object(service, '_client_instance', return_value=client), \
             patch.object(service, '_require_arm_ready'), \
             patch.object(service, '_require_locomotion'), \
             patch('backend.shared.control.service.time.monotonic', side_effect=lambda: clock[0]):
            service.stream_velocity(lambda dt: next(values), stop_event=event)
        self.last_stream_velocity = service.last_stream_velocity
        return [call.args[:3] for call in client.SetVelocity.call_args_list]

    def test_gate_zeroes_forward_command_and_final_stop_is_sent(self):
        sent = self.stream(lambda desired: (0.0, desired[1], desired[2]), [(0.3, 0, 0.2)] * 5 + [None])
        self.assertTrue(all(v[0] == 0.0 for v in sent))
        self.assertGreater(sent[-2][2], 0)
        self.assertEqual(self.last_stream_velocity, sent[-2])
        self.assertEqual(sent[-1], (0.0, 0.0, 0.0))

    def test_gate_cannot_increase_or_reverse_velocity(self):
        for gate in (lambda d: (d[0] * 2, d[1], d[2]), lambda d: (-d[0], d[1], d[2])):
            with self.assertRaises(RobotControlError):
                self.stream(gate, [(0.2, 0, 0)] * 3 + [None])

    def test_gate_exception_stops_stream_with_zero(self):
        def broken(_):
            raise RuntimeError('bridge gone')
        service = RobotControlService(network_interface='test')
        service.autonomous_gate = broken
        client = Mock()
        client.SetVelocity.return_value = 0
        with patch.object(service, '_client_instance', return_value=client), \
             patch.object(service, '_require_arm_ready'), \
             patch.object(service, '_require_locomotion'):
            with self.assertRaises(RobotControlError):
                service.stream_velocity(lambda dt: (0.2, 0, 0), stop_event=threading.Event())
        self.assertEqual(client.SetVelocity.call_args_list[-1].args[:3], (0.0, 0.0, 0.0))


class NavigationTests(unittest.TestCase):
    def test_nav2_goal_tolerances_match(self):
        path = Path(__file__).resolve().parents[3] / 'backend/features/lidar_slam/launch/config/nav2.yaml'
        text = path.read_text()
        values = [re.search(r'^ *%s: ([0-9.]+)' % name, text, re.M).group(1)
                  for name in ('xy_goal_tolerance', 'goal_dist_tol')]
        self.assertEqual(values[0], values[1])

    def test_costmaps_keep_depth_apart_from_the_lidar(self):
        # In one layer the head-height lidar would clear low obstacles.
        import yaml
        path = Path(__file__).resolve().parents[3] / 'backend/features/lidar_slam/launch/config/nav2.yaml'
        config = yaml.safe_load(path.read_text())
        for name in ('local_costmap', 'global_costmap'):
            layers = config[name][name]['ros__parameters']
            self.assertIn('depth_layer', layers['plugins'])
            self.assertEqual(layers['obstacle_layer']['observation_sources'], 'scan')
            self.assertEqual(layers['depth_layer']['depth']['topic'], '/depth_scan')
            self.assertGreater(layers['inflation_layer']['inflation_radius'],
                               SETTINGS['footprint_half_width_m'] + SETTINGS['margin_m'])

    def test_cmd_vel_is_clamped_and_stale_is_zero(self):
        fresh = {'cmd_vel': {'vx': 0.9, 'vy': 0.4, 'wz': -2.0, 'age_s': 0.1}}
        self.assertEqual(command_from(fresh)[0], (0.5, 0.0, -1.0))
        stale = {'cmd_vel': {'vx': 0.2, 'vy': 0.0, 'wz': 0.0, 'age_s': 0.8}}
        self.assertEqual(command_from(stale)[0], ZERO)
        self.assertEqual(command_from({'cmd_vel': {'vx': float('nan'), 'wz': 0, 'age_s': 0}})[0], ZERO)
        self.assertEqual(command_from({})[0], ZERO)

    def test_in_place_turns_keep_the_side_nav2_asks_for(self):
        for vx, wz in ((0.0, 0.9), (0.0, -0.9), (0.4, 0.3)):
            command = {'cmd_vel': {'vx': vx, 'vy': 0, 'wz': wz, 'age_s': 0.1}}
            self.assertEqual(command_from(command)[0], (vx, 0.0, wz))

    def lidar(self, **status):
        lidar = Mock()
        base = {'mode': 'navigation', 'running': True, 'gate': {'fresh': True, 'enabled': True},
                'depth': {'ready': True, 'reason': None}, 'pose': {'age_s': 0.1}}
        base.update(status)
        lidar.status.return_value = base
        lidar.navigation_active.return_value = True
        lidar.imu_heading.return_value = None
        lidar.clear_heading.return_value = None
        lidar.front_problem.return_value = 'D415 sees an obstacle 0.42 m ahead'
        return lidar

    def test_start_requires_navigation_fresh_scan_gate_and_pose(self):
        controller = Mock(network_interface='test', last_stream_velocity=None)
        for status in ({'mode': 'mapping'}, {'gate': {'fresh': False, 'enabled': True}},
                       {'gate': {'fresh': True, 'enabled': False}}, {'pose': None},
                       {'depth': {'ready': False, 'reason': 'D415 floor is not calibrated'}}):
            with self.subTest(status=status):
                service = RobotNavigationService(self.lidar(**status), controller)
                with self.assertRaises(NavigationError):
                    service.start(1.0, 0.0, 0.0)
        controller.stream_velocity.assert_not_called()

    def test_session_follows_cmd_vel_until_goal_succeeds(self):
        lidar = self.lidar()
        states = iter([{'state': 'ACTIVE', 'cmd_vel': {'vx': 0.2, 'vy': 0, 'wz': 0.1, 'age_s': 0.05}},
                       {'state': 'ACTIVE', 'cmd_vel': {'vx': 0.2, 'vy': 0, 'wz': 0.1, 'age_s': 0.9}},
                       {'state': 'SUCCEEDED'}])
        lidar.navigation.side_effect = lambda: next(states, {'state': 'SUCCEEDED'})
        controller = Mock(network_interface='test', last_stream_velocity=None)
        outputs = []

        def stream(target, *, stop_event, recheck_locomotion):
            self.assertTrue(recheck_locomotion)
            while True:
                value = target(0.05)
                if value is None:
                    return
                outputs.append(value)
        controller.stream_velocity.side_effect = stream
        service = RobotNavigationService(lidar, controller)
        service.start(1.0, 2.0, 0.0)
        service._thread.join(2)
        self.assertEqual(outputs, [(0.2, 0.0, 0.1), ZERO])
        self.assertEqual(service.status()['state'], 'Goal reached')
        lidar.cancel_goal.assert_not_called()
        lidar.localize_after_stop.assert_called_once_with()

    def test_session_trace_records_commands_pose_and_imu_without_changing_them(self):
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ACTIVE', 'cmd_vel': {'vx': 0.0, 'vy': 0, 'wz': -0.5, 'age_s': 0.05}}
        lidar.map_pose.return_value = {'x': 1.0, 'y': 2.0, 'yaw': 1.5708}
        lidar.last_gate.return_value = {'allowed': [0.0, 0.0, -0.5], 'blocked': []}
        imu = Mock(return_value={'imu': {'rpy_deg': [1.5, -3.0, 42.0], 'gyroscope_rad_s': [0.1, -0.2, -0.45]}})
        controller = Mock(network_interface='test', last_stream_velocity=(0.0, 0.0, -0.075))
        outputs = []

        def stream(target, *, stop_event, recheck_locomotion):
            for _ in range(3):
                outputs.append(target(0.05))
                time.sleep(0.21)
        controller.stream_velocity.side_effect = stream
        service = RobotNavigationService(lidar, controller, imu=imu)
        service.start(1.0, 2.0, 0.0)
        service._thread.join(3)
        self.assertEqual(outputs, [(0.0, 0.0, -0.5)] * 3)
        trace = service.trace()
        self.assertEqual(trace['goal'], [1.0, 2.0, 0.0])
        self.assertEqual(len(trace['samples']), 3)
        row = trace['samples'][0]
        self.assertEqual((row['command'], row['nav2'][:2], row['pose'], row['imu']),
                         ([0.0, 0.0, -0.5], [0.0, -0.5], [1.0, 2.0, 90.0], [42.0, -0.45]))
        self.assertEqual((row['sent'], row['tilt']), ([0.0, 0.0, -0.075], [1.5, -3.0, 0.1, -0.2]))
        # A failing IMU or lidar read only drops that field.
        imu.side_effect = RuntimeError('no imu')
        service._sample(1.0, {'state': 'ACTIVE'}, ZERO, 'x')
        self.assertNotIn('imu', service.trace()['samples'][-1])
        self.assertNotIn('tilt', service.trace()['samples'][-1])

    def stopped_session(self, end, failure=None):
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ACTIVE'}
        controller = Mock(network_interface='test', last_stream_velocity=None)

        def stream(target, *, stop_event, recheck_locomotion):
            stop_event.wait(2)
            if failure:
                raise failure
        controller.stream_velocity.side_effect = stream
        service = RobotNavigationService(lidar, controller)
        service.start(1.0, 2.0, 0.0)
        getattr(service, end)()
        service._thread.join(3)
        self.assertFalse(service.status()['running'])
        lidar.cancel_goal.assert_called_once_with()
        return lidar

    def test_user_stop_cancels_goal_then_localizes_once(self):
        lidar = self.stopped_session('stop')
        lidar.localize_after_stop.assert_called_once_with()
        names = [call[0] for call in lidar.mock_calls]
        self.assertLess(names.index('cancel_goal'), names.index('localize_after_stop'))

    def test_shutdown_or_failed_stop_does_not_localize(self):
        self.stopped_session('shutdown').localize_after_stop.assert_not_called()
        self.stopped_session('stop', RobotControlError('stop failed')).localize_after_stop.assert_not_called()

    def test_expired_lease_stops_and_cancels_goal(self):
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ACTIVE', 'cmd_vel': {'vx': 0.2, 'vy': 0, 'wz': 0, 'age_s': 0}}
        controller = Mock(network_interface='test', last_stream_velocity=None)

        def stream(target, *, stop_event, recheck_locomotion):
            with service._lock:
                service._lease_at -= 5.0
            self.assertIsNone(target(0.05))
        controller.stream_velocity.side_effect = stream
        service = RobotNavigationService(lidar, controller)
        token = service.start(1.0, 0.0, 0.0)['lease_token']
        service._thread.join(2)
        lidar.cancel_goal.assert_called_once()
        with self.assertRaises(NavigationError):
            service.heartbeat(token)
        lidar.localize_after_stop.assert_not_called()

    def session_outputs(self, command, blocked, **nav):
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ACTIVE', 'cmd_vel': dict(command, vy=0, age_s=0.05), **nav}
        lidar.front_blocked.return_value = blocked
        controller = Mock(network_interface='test', last_stream_velocity=None)
        outputs = []
        controller.stream_velocity.side_effect = lambda target, **_: outputs.append(target(0.05))
        service = RobotNavigationService(lidar, controller)
        service.start(1.0, 0.0, 0.0, max_turn=0.9)
        service._thread.join(2)
        return outputs

    def test_blocked_front_waits_first_and_free_front_drives(self):
        self.assertEqual(self.session_outputs({'vx': 0.4, 'wz': 0.3}, True), [ZERO])
        self.assertEqual(self.session_outputs({'vx': 0.4, 'wz': 0.3}, False), [(0.4, 0.0, 0.3)])

    def test_robot_waits_without_spinning_when_there_is_no_way_around(self):
        self.assertEqual(self.session_outputs({'vx': 0.4, 'wz': 0.3}, True, detour='blocked'), [ZERO])
        self.assertEqual(self.session_outputs({'vx': 0.0, 'wz': 0.9}, False, detour='blocked'), [ZERO])
        # The planner may still find a way: keep approaching while the front is clear.
        self.assertEqual(self.session_outputs({'vx': 0.4, 'wz': 0.0}, False, detour='blocked'), [(0.4, 0.0, 0.0)])

    def test_turn_at_an_obstacle_is_measured_and_not_repeated_by_late_images(self):
        turn, heading, rate, asked = TurnControl(1.0), 0.0, 0.0, []

        def clear(side, limit):
            asked.append(side)
            return -0.5
        moved = []
        for _ in range(60):            # the picture stays "blocked" for the whole time
            velocity, label = turn.apply((0.4, 0.0, -0.3), True, False, 0.05, (heading, rate), clear)
            rate += max(-0.2, min(0.2, velocity[2] - rate))     # follows late, coasts
            heading += rate * 0.05
            moved.append(velocity)
            if turn.pause > 0 and turn.pause < 0.1:
                break
        self.assertEqual(asked, [-0.3])
        self.assertEqual({v[2] for v in moved}, {0.0, -1.0})    # one side only
        self.assertAlmostEqual(heading, -0.5, delta=0.15)
        self.assertEqual(turn.apply((0.4, 0.0, -0.3), False, False, 0.2, (heading, 0.0), clear)[1],
                         'Turning away from an obstacle')
        self.assertEqual(turn.apply((0.4, 0.0, -0.3), False, False, 0.05, (heading, 0.0), clear)[0], (0.4, 0.0, -0.3))

    def test_turns_at_an_obstacle_become_rare_but_do_not_end(self):
        turn, times = TurnControl(1.0), []
        for i in range(1200):
            turn.turned = 0.0
            turn.apply((0.4, 0.0, 0.3), True, False, 0.05, None, lambda side, limit: times.append(i * 0.05) or 0.2)
        gaps = [b - a for a, b in zip(times, times[1:])]
        self.assertLess(gaps[0], 3)
        self.assertGreater(gaps[-1], 7)
        self.assertGreater(times[-1], 45)

    def test_clear_heading_finds_the_free_side_of_a_narrow_passage(self):
        def free(points, prefer=0.0):
            return lidar_gate.clear_heading([(points, lidar_gate.for_depth(SETTINGS, 2))], prefer)
        left = [(0.55 + i * 0.05, 0.25 + j * 0.05) for i in range(4) for j in range(4)]
        self.assertLess(free(left), 0)                                  # as on 2026-12-28: turn right
        self.assertGreater(free([(x, -y) for x, y in left]), 0)
        self.assertGreater(free([(0.6, 0.0), (0.6, 0.02)], 1.0), 0)     # straight ahead: the plan decides
        self.assertLess(free([(0.6, 0.0), (0.6, 0.02)], -1.0), 0)
        self.assertIsNone(free([(0.6, y / 20) for y in range(-60, 61)]))
        self.assertEqual(free([]), 0.0)

    # D415 cells where the robot stood waiting on 2026-12-28: a passage about 0.75 m wide.
    PASSAGE = [
        (0.37, 0.49), (0.38, -0.62), (0.38, -0.57), (0.38, 0.44), (0.38, 0.47), (0.39, -0.62), (0.42, -0.68),
        (0.42, -0.62), (0.42, -0.57), (0.42, -0.53), (0.42, -0.52), (0.42, 0.42), (0.42, 0.47), (0.42, 0.49),
        (0.43, -0.56), (0.43, 0.45), (0.44, -0.66), (0.44, -0.61), (0.45, -0.71), (0.47, -0.68), (0.47, -0.62),
        (0.47, -0.53), (0.47, -0.51), (0.47, 0.42), (0.47, 0.45), (0.47, 0.47), (0.48, -0.61), (0.48, -0.56),
        (0.48, 0.4), (0.49, -0.66), (0.51, -0.76), (0.52, -0.5), (0.53, -0.78), (0.53, -0.72), (0.53, -0.62),
        (0.53, -0.57), (0.53, -0.55), (0.53, -0.53), (0.53, 0.38), (0.53, 0.41), (0.53, 0.42), (0.54, -0.65),
        (0.54, -0.6), (0.54, 0.36), (0.55, -0.7), (0.56, -0.75), (0.57, -0.78), (0.57, -0.72), (0.57, -0.68),
        (0.57, -0.62), (0.57, -0.57), (0.57, -0.53), (0.57, -0.49), (0.57, 0.38), (0.57, 0.42), (0.58, -0.59),
        (0.58, -0.54), (0.58, 0.42), (0.59, -0.64), (0.59, 0.37), (0.6, -0.69), (0.61, -0.74), (0.62, -0.72),
        (0.62, -0.68), (0.62, -0.62), (0.62, -0.57), (0.62, 0.28), (0.62, 0.33), (0.62, 0.38), (0.62, 0.42),
        (0.62, 0.47), (0.62, 0.48), (0.63, -0.58), (0.63, -0.54), (0.63, 0.43), (0.64, -0.63), (0.64, 0.38),
        (0.65, -0.68), (0.65, 0.28), (0.65, 0.33), (0.66, -0.73), (0.66, 0.23), (0.68, -0.72), (0.68, -0.68),
        (0.68, -0.62), (0.68, -0.58), (0.68, -0.57), (0.68, 0.23), (0.68, 0.28), (0.68, 0.33), (0.68, 0.38),
        (0.68, 0.42), (0.68, 0.43), (0.68, 0.53), (0.69, -0.63), (0.69, 0.34), (0.69, 0.39), (0.7, -0.72),
        (0.7, -0.68), (0.7, 0.29), (0.71, -0.78), (0.71, 0.24), (0.72, -0.78), (0.72, -0.72), (0.72, -0.68),
        (0.72, -0.62), (0.72, -0.57), (0.72, 0.19), (0.72, 0.23), (0.72, 0.28), (0.72, 0.33), (0.72, 0.38),
        (0.72, 0.47), (0.72, 0.49), (0.72, 0.53), (0.73, -0.57), (0.74, -0.62), (0.74, 0.34), (0.74, 0.39),
        (0.75, -0.67), (0.75, 0.29), (0.76, -0.77), (0.76, -0.72), (0.76, 0.24), (0.78, -0.78), (0.78, -0.72),
        (0.78, -0.68), (0.78, -0.62), (0.78, -0.57), (0.78, -0.56), (0.78, 0.23), (0.78, 0.28), (0.78, 0.33),
        (0.78, 0.38), (0.78, 0.42), (0.78, 0.53), (0.79, -0.61), (0.79, 0.35), (0.79, 0.4), (0.8, -0.71),
        (0.8, -0.66), (0.8, 0.3), (0.81, 0.25), (0.81, 0.56), (0.82, -0.68), (0.82, -0.62), (0.82, -0.57),
        (0.82, -0.53), (0.82, 0.28), (0.82, 0.33), (0.82, 0.38), (0.82, 0.42), (0.83, -0.55), (0.83, 0.46),
        (0.84, -0.6), (0.85, -0.7), (0.85, -0.65), (0.85, 0.31), (0.86, 0.26), (0.87, 0.51), (0.88, -0.72),
        (0.88, -0.68), (0.88, -0.62), (0.88, -0.57), (0.88, 0.28), (0.89, -0.6), (0.9, -0.69), (0.9, -0.65),
        (0.91, -0.74), (0.93, -0.72), (0.93, -0.68), (0.93, -0.62), (0.94, -0.64), (0.95, -0.69),
        (0.96, -0.74), (0.97, -0.72), (0.97, -0.68),
    ]

    def test_recorded_narrow_passage_has_a_free_heading(self):
        settings = lidar_gate.for_depth(SETTINGS, 2)
        self.assertTrue(lidar_gate.evaluate(self.PASSAGE, settings)['front']['blocked'])
        angle = lidar_gate.clear_heading([(self.PASSAGE, settings)], -0.37)
        self.assertAlmostEqual(math.degrees(angle), -12, delta=4)
        turned = [(math.cos(angle) * x + math.sin(angle) * y, -math.sin(angle) * x + math.cos(angle) * y)
                  for x, y in self.PASSAGE]
        self.assertFalse(lidar_gate.evaluate(turned, settings)['front']['blocked'])

    def test_session_ends_with_a_message_after_60_s_without_progress(self):
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ACTIVE', 'cmd_vel': {'vx': 0.4, 'vy': 0, 'wz': 0.0, 'age_s': 0.05}}
        lidar.front_blocked.return_value = True
        controller = Mock(network_interface='test', last_stream_velocity=(0.0, 0.0, 0.0))
        shown, steps = [], []

        def stream(target, **_):
            for i in range(700):
                target(0.1)
                steps.append(i * 0.1)
                shown.append(service.status()['waiting'])
        controller.stream_velocity.side_effect = stream
        service = RobotNavigationService(lidar, controller)
        service.start(1.0, 0.0, 0.0)
        service._thread.join(5)
        self.assertAlmostEqual(steps[-1], 60, delta=0.5)
        self.assertIsNone(shown[10])
        self.assertEqual(shown[300], {'reason': 'D415 sees an obstacle 0.42 m ahead', 'seconds': 30, 'limit_s': 60})
        status = service.status()
        self.assertEqual(status['state'], 'Stopped: cannot reach the goal')
        self.assertIn('Cannot reach the goal: D415 sees an obstacle 0.42 m ahead', status['error'])
        self.assertIsNone(status['waiting'])
        lidar.cancel_goal.assert_called_once_with()

    def test_driving_restarts_the_wait_and_aborted_is_reported(self):
        wait = WaitLimit()
        for _ in range(100):
            wait.update((0.0, 0.0, 1.0), 0.1)
        self.assertAlmostEqual(wait.seconds, 10, places=3)
        for _ in range(4):
            wait.update((0.4, 0.0, 0.0), 0.1)
        self.assertLess(wait.seconds, 0.2)
        lidar = self.lidar()
        lidar.navigation.return_value = {'state': 'ABORTED'}
        controller = Mock(network_interface='test', last_stream_velocity=None)
        controller.stream_velocity.side_effect = lambda target, **_: target(0.05)
        service = RobotNavigationService(lidar, controller)
        service.start(1.0, 0.0, 0.0)
        service._thread.join(2)
        self.assertIn('Cannot reach the goal', service.status()['error'])

    def test_flickering_side_does_not_stop_a_turn(self):
        turn = TurnControl(1.0)
        outputs = [turn.apply((0.0, 0.0, 1.0 if i % 2 else -1.0), False, False, 0.05)[0] for i in range(15)]
        self.assertEqual(set(outputs), {(0.0, 0.0, -1.0)})
        # Later the other side is taken, for example after turning past the heading.
        for _ in range(4):
            last = turn.apply((0.0, 0.0, 1.0), False, False, 0.05)[0]
        self.assertEqual(last, (0.0, 0.0, 1.0))

    def test_session_ends_when_the_robot_only_turns(self):
        turn = TurnControl(1.0)
        with self.assertRaises(NavigationError):
            for i in range(200):       # right and left again with single free steps, as on 2026-12-28
                turn.apply((0.0, 0.0, 1.0 if i // 40 % 2 else -1.0), False, False, 0.05)
                if i % 60 == 0:
                    turn.apply((0.4, 0.0, 0.2), False, False, 0.05)

    def test_camera_is_reserved_for_the_session_only(self):
        for failure in (None, Ros2LidarError('No answer'), PathError('wall')):
            lidar, camera = self.lidar(), Mock()
            lidar.navigation.return_value = {'state': 'SUCCEEDED'}
            lidar.send_goal.side_effect = failure
            controller = Mock(network_interface='test', last_stream_velocity=None)
            controller.stream_velocity.side_effect = lambda target, **_: target(0.05)
            service = RobotNavigationService(lidar, controller, camera=camera)
            if failure:
                with self.assertRaises(Exception):
                    service.start(1.0, 0.0, 0.0)
            else:
                service.start(1.0, 0.0, 0.0)
                service._thread.join(2)
            camera.acquire.assert_called_once_with('navigation')
            camera.release.assert_called_once_with('navigation')

    def test_no_camera_means_no_goal(self):
        lidar, camera = self.lidar(), Mock()
        camera.acquire.side_effect = RuntimeError('Start the ROS2 camera node')
        with self.assertRaises(NavigationError):
            RobotNavigationService(lidar, Mock(network_interface='test', last_stream_velocity=None), camera=camera).start(1.0, 0.0, 0.0)
        lidar.send_goal.assert_not_called()

    def test_failed_goal_send_cancels_and_does_not_stream(self):
        lidar = self.lidar()
        lidar.send_goal.side_effect = Ros2LidarError('No answer from the lidar bridge')
        controller = Mock(network_interface='test', last_stream_velocity=None)
        service = RobotNavigationService(lidar, controller)
        with self.assertRaises(Ros2LidarError):
            service.start(1.0, 0.0, 0.0)
        lidar.cancel_goal.assert_called_once()
        controller.stream_velocity.assert_not_called()


if __name__ == '__main__':
    unittest.main()

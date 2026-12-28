"""Manage the ROS2 lidar, SLAM (slam_toolbox) and navigation (Nav2) processes.

ROS2 runs in separate subprocesses (Foxy plus the lidar colcon workspace) in
the same local ROS domain as the RealSense camera; the Unitree backend process
never imports rclpy. Data comes back through the latest-sample files written
by backend/features/lidar_slam/worker.py.

While mapping or navigating a fourth process turns D415 depth into obstacles
(backend/features/robot_navigation/depth_worker.py) for the costmaps and the gate. While
mapping it also records low obstacles, saved with the map as a separate layer.

The lidar gate (backend/features/lidar_slam/lidar_gate.py) limits autonomous velocity commands
only. It is armed while the user keeps the lidar started: a stale scan, a
crashed driver or a missing worker then stops autonomous motion instead of
letting it run unchecked.
"""
import json
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
import uuid
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from backend.core.paths import PROJECT_ROOT as REPOSITORY
from backend.features.lidar_slam import drawn_path, keepout, lidar_gate, map_files
from backend.features.robot_navigation import low_obstacles
from backend.features.robot_navigation.depth_monitor import MIN_CELLS, NO_FLOOR, DepthMonitor
from backend.infrastructure.ros2.runtime import ros_environment, ros_prefix

LAUNCH_DIRECTORY = Path(__file__).resolve().parent / 'launch'
MAP_NAME = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
MODES = ('off', 'mapping', 'navigation')
# Keep-out zones are enforced by the gate only with a map pose at most this old.
ZONE_POSE_MAX_AGE_S = 1.0
# On the R1 head mount the lidar's 0° points to the robot's left: rotate the
# scan +90° about z so robot forward (base_link +x) is the lidar's -90° side.
LIDAR_YAW_DEFAULT = math.pi / 2
# Self-filter box margin beyond the gate footprint (metres).
SELF_FILTER_MARGIN = 0.03
IMU_ROWS = 40              # 2 s at the 20 Hz telemetry rate
COAST_S = 0.7              # the R1 coasts about this long after vx drops to 0
# ros2 launch reports a node that crashed; SIGINT/SIGTERM exits are normal stops.
NODE_DIED = re.compile(r'\[ERROR\] \[([\w.-]+)\]: process has died \[pid (\d+), exit code (-?\d+)')
NORMAL_EXIT_CODES = {0, -2, -15, 130, 143}
CORE_LIMIT_BYTES = 1 << 30


def allow_core_dumps():
    """preexec_fn: let crashing ROS nodes write a core file (kernel core_pattern) for gdb."""
    import resource
    try:
        _, hard = resource.getrlimit(resource.RLIMIT_CORE)
        limit = CORE_LIMIT_BYTES if hard == resource.RLIM_INFINITY else min(CORE_LIMIT_BYTES, hard)
        resource.setrlimit(resource.RLIMIT_CORE, (limit, hard))
    except (ValueError, OSError):
        pass


class Ros2LidarError(RuntimeError):
    pass


def default_serial_port():
    by_id = Path('/dev/serial/by-id')
    if by_id.is_dir():
        for entry in sorted(by_id.iterdir()):
            if 'CP210' in entry.name:
                return str(entry)
    return '/dev/ttyUSB0'


def env_float(name, default):
    try:
        value = float(os.getenv(name, default))
    except ValueError:
        return float(default)
    return value if math.isfinite(value) else float(default)


class Ros2LidarService:
    def __init__(self, maps_directory=None):
        self._lock = threading.RLock()
        # The gate runs inside the 20 Hz command loop: it only takes this short
        # lock, never the lifecycle lock held while processes start or stop.
        self._gate_lock = threading.Lock()
        self._localize_lock = threading.Lock()
        # Bumped on every mode change or stop, so a pending automatic
        # localization never sets a pose on a different map or session.
        self._mode_serial = 0
        self._localization = None
        self._launcher = ThreadPoolExecutor(max_workers=1, thread_name_prefix='lidar-launcher')
        self._processes = {}
        self._logs = deque(maxlen=200)
        self._directory = None
        self._armed = False
        self._mode = 'off'
        self._map_name = None
        self._error = None
        self._gate_settings = dict(lidar_gate.DEFAULT_SETTINGS)
        self._last_gate = None
        self._zones = []          # keep-out zones of the active navigation map (gate lock)
        self._low = (0, [])       # (version, points) of its recorded low obstacles (gate lock)
        self._node_crash = None   # first ROS node of the SLAM/Nav2 launch that crashed
        self._cache = {}
        self._imu_rows = deque(maxlen=IMU_ROWS)
        self._translated_at = 0.0
        # (vx, vy, wz) last sent by a navigation session, None without one (set at startup).
        self.sent_velocity = lambda: None
        self.python = os.getenv('R1_ROS_PYTHON', '/usr/bin/python3')
        self.workspace = Path(os.path.expanduser(os.getenv('R1_LIDAR_WS', '~/ros2_lidar_ws'))) / 'install'
        self.serial_port = os.getenv('R1_LIDAR_SERIAL_PORT') or default_serial_port()
        self.mount = {
            'x': env_float('R1_LIDAR_X', 0.0), 'y': env_float('R1_LIDAR_Y', 0.0),
            'z': env_float('R1_LIDAR_Z', 1.30), 'yaw': env_float('R1_LIDAR_YAW', LIDAR_YAW_DEFAULT),
            'roll': env_float('R1_LIDAR_ROLL', 0.0),
        }
        self.depth = DepthMonitor(self._read_json, self._path, lambda name: self._alive(name),
                                  lambda kind, **values: self._request(kind, target='depth', **values))
        self.maps_directory = Path(maps_directory or os.getenv('R1_MAPS_DIR', str(REPOSITORY / 'data/maps')))

    # --- configuration --------------------------------------------------------
    def configuration_error(self):
        if not Path(self.python).is_file():
            return 'ROS Python not found: ' + self.python
        prefix = ros_prefix()
        if not (prefix / 'share/nav2_bt_navigator').is_dir():
            return 'ROS2 Nav2 is not installed at %s.' % prefix
        for package in ('sllidar_ros2', 'rf2o_laser_odometry', 'slam_toolbox'):
            if not (self.workspace / 'share' / package).is_dir():
                return 'Lidar workspace not built: run deploy/ros2/setup_lidar_ws.sh (%s missing).' % package
        return None

    def _environment(self):
        env = ros_environment(overlays=(self.workspace,))
        env['PYTHONUNBUFFERED'] = '1'
        env['RCUTILS_COLORIZED_OUTPUT'] = '0'
        return env

    def _ros2_launch(self, launch_file, **arguments):
        return [self.python, '-c', 'from ros2cli.cli import main; raise SystemExit(main())',
                'launch', str(LAUNCH_DIRECTORY / launch_file),
                *['%s:=%s' % (key, value) for key, value in arguments.items()]]

    def _launch(self, name, command):
        guarded = [self.python, '-m', 'backend.infrastructure.process.guard', str(os.getpid()), *command]
        # The parent-death signal follows the spawning thread; keep it alive.
        process = self._launcher.submit(
            subprocess.Popen, guarded, env=self._environment(), cwd=str(REPOSITORY),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True, text=True,
            preexec_fn=allow_core_dumps if name == 'slam' else None,
        ).result()
        self._processes[name] = process

        def output():
            for line in process.stdout:
                self._logs.append('%s: %s' % (name, line.rstrip()[:600]))
                died = NODE_DIED.search(line) if name == 'slam' else None
                if died and int(died.group(3)) not in NORMAL_EXIT_CODES and self._processes.get(name) is process:
                    if self._node_crash is None:
                        self._node_crash = {'node': died.group(1), 'pid': int(died.group(2)),
                                            'exit_code': int(died.group(3)), 'at': time.time()}
            process.stdout.close()
        threading.Thread(target=output, name='lidar-%s-log' % name, daemon=True).start()

    def _alive(self, name):
        process = self._processes.get(name)
        return process is not None and process.poll() is None

    def _terminate(self, name):
        process = self._processes.pop(name, None)
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=8)
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)

    # --- IPC files ------------------------------------------------------------
    def _path(self, name):
        return None if self._directory is None else Path(self._directory.name) / name

    def _read_json(self, name):
        path = self._path(name)
        if path is None:
            return {}
        try:
            # Jetson can give consecutive writes the same timestamp. Always
            # read the small pose used by the keep-out check and the depth
            # obstacles used by the gate. The worker
            # atomically replaces larger snapshots, changing their inode.
            if name in ('pose.json', 'depth.json'):
                return json.loads(path.read_text())
            stat = path.stat()
            version = (stat.st_ino, stat.st_mtime_ns, stat.st_size)
            cached = self._cache.get(name)
            if cached and cached[0] == version:
                return cached[1]
            value = json.loads(path.read_text())
        except (OSError, ValueError):
            return {}
        self._cache[name] = (version, value)
        return value

    def _request(self, kind, timeout=5.0, target='worker', **values):
        if self._directory is None or not self._alive(target):
            raise Ros2LidarError('Start the lidar first.' if target == 'worker'
                                 else 'Start mapping or load a map first: the D415 obstacle worker is not running.')
        prefix = '' if target == 'worker' else target + '_'
        request_id = uuid.uuid4().hex
        requests = self._path(prefix + 'requests')
        tmp = requests / ('.%s.tmp' % request_id)
        tmp.write_text(json.dumps(dict(values, id=request_id, type=kind)))
        os.replace(tmp, requests / ('%d-%s.json' % (time.time_ns(), request_id)))
        ack = self._path(prefix + 'acks') / ('%s.json' % request_id)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                result = json.loads(ack.read_text())
            except (OSError, ValueError):
                time.sleep(0.05)
                continue
            ack.unlink()
            if not result.get('ok'):
                raise Ros2LidarError(result.get('error') or 'ROS2 lidar request failed.')
            return result
        # Unknown outcome: report it; the caller must check status, not retry.
        raise Ros2LidarError('No answer from the lidar bridge for %s; check the status before retrying.' % kind)

    # --- scan and gate --------------------------------------------------------
    def scan(self):
        """Newest scan in base_link and its age, or None."""
        scan = self._read_json('scan.json')
        received = scan.get('received_at')
        if not isinstance(received, (int, float)):
            return None, None
        age = time.monotonic() - received
        return scan, age

    def gate_state(self):
        with self._gate_lock:
            settings = dict(self._gate_settings)
            armed = self._armed
        running = self._alive('driver') and self._alive('worker')
        scan, age = self.scan()
        fresh = (running and scan is not None and 0 <= age <= settings['max_age_s']
                 and isinstance(scan.get('points'), list))
        directions = lidar_gate.evaluate(scan['points'], settings) if fresh else None
        return {'armed': armed, 'enabled': settings['enabled'], 'fresh': fresh,
                'age_s': None if age is None else round(age, 3), 'directions': directions}

    def autonomous_gate(self, desired):
        """Velocity filter for RobotControlService.stream_velocity (autonomous modes only).

        Independent checks: the lidar corridors and, on a navigation map, the
        same corridors for D415 obstacles (when the gate is enabled), and the
        keep-out zones of the map.
        """
        with self._gate_lock:
            if not self._armed:
                return desired
            enabled = self._gate_settings['enabled']
            zones = list(self._zones)
            settings = dict(self._gate_settings)
        if not enabled and not zones:
            return desired
        result, reasons = desired, []
        if enabled:
            state = self.gate_state()
            if not state['fresh']:
                result, reasons = (0.0, 0.0, 0.0), ['lidar data stale']
            else:
                result, reasons = lidar_gate.apply(desired, state['directions'])
                if self._mode == 'navigation':
                    result, more = self._depth_gate(result, settings)
                    reasons = reasons + more
        if zones and (result[0] or result[1]):
            pose = self.map_pose(ZONE_POSE_MAX_AGE_S)
            if pose is None:
                result, more = (0.0, 0.0, result[2]), ['map pose stale (keep-out zones)']
            else:
                result, more = keepout.apply(result, pose, zones, settings)
            reasons = reasons + more
        with self._gate_lock:
            self._last_gate = {'at': time.monotonic(), 'requested': list(desired),
                               'allowed': list(result), 'blocked': reasons}
        return result

    def _depth_gate(self, desired, settings):
        depth = self.depth.state(settings)
        if not depth['ready']:
            return (0.0, 0.0, 0.0), [depth['reason']]
        if depth['blind'] and (desired[0] or desired[1]):
            return (0.0, 0.0, desired[2]), ['D415 sees nothing (covered or too close)']
        result, reasons = lidar_gate.apply(desired, depth['directions'])
        if result[0] > 0 and not depth['floor_clear']:
            return (0.0, result[1], result[2]), [NO_FLOOR]
        return result, ['%s (D415)' % reason for reason in reasons]

    def front_blocked(self):
        """True while an obstacle is in the front corridor or the D415 sees no free floor there."""
        with self._gate_lock:
            settings = dict(self._gate_settings)
        depth = self.depth.state(settings)
        if depth['ready'] and not depth['floor_clear']:
            return True
        states = (self.gate_state()['directions'], depth['directions'])
        return any(directions is not None and directions['front']['blocked'] for directions in states)

    def front_problem(self):
        """What blocks the front corridor, as a text for the page, or None."""
        with self._gate_lock:
            settings = dict(self._gate_settings)
        depth = self.depth.state(settings)
        lidar = self.gate_state()['directions']
        found = [(state['front']['nearest_m'], source, text) for source, state, text in (
            ('lidar', lidar, lidar and lidar_gate.obstacle_text(lidar)), ('D415', depth['directions'], depth['obstacle']))
            if state is not None and state['front']['blocked']]
        if found:
            return '%s sees an obstacle %s' % min(found)[1:]
        return NO_FLOOR if depth['ready'] and not depth['floor_clear'] else None

    def clear_heading(self, prefer, limit):
        """Turn in place that frees the front corridor for both sensors, None without one."""
        with self._gate_lock:
            settings = dict(self._gate_settings)
        scan, _ = self.scan()
        return lidar_gate.clear_heading(
            (((scan or {}).get('points') or [], settings),
             (self._read_json('depth.json').get('points') or [], lidar_gate.for_depth(settings, MIN_CELLS))),
            prefer, limit)

    def imu_heading(self):
        """(heading rad, turn rate rad/s) from the IMU, None when older than 0.3 s."""
        rows = list(self._imu_rows)[-3:]
        if len(rows) < 3 or time.monotonic() - rows[-1][0] > 0.3 or rows[-1][0] <= rows[0][0]:
            return None
        turned = math.atan2(math.sin(rows[-1][1] - rows[0][1]), math.cos(rows[-1][1] - rows[0][1]))
        return rows[-1][1], turned / (rows[-1][0] - rows[0][0])

    def last_gate(self):
        with self._gate_lock:
            return dict(self._last_gate) if self._last_gate else None

    def map_pose(self, max_age):
        """Newest map -> base_link pose if at most `max_age` seconds old, else None."""
        pose = self._read_json('pose.json')
        updated = pose.get('updated_at')
        if not isinstance(updated, (int, float)) or not 0 <= time.monotonic() - updated <= max_age:
            return None
        try:
            values = {key: float(pose[key]) for key in ('x', 'y', 'yaw')}
        except (KeyError, TypeError, ValueError):
            return None
        return values if all(math.isfinite(v) for v in values.values()) else None

    def set_gate_settings(self, values):
        with self._gate_lock:
            try:
                self._gate_settings = lidar_gate.validate_settings(values, self._gate_settings)
            except ValueError as exc:
                raise Ros2LidarError(str(exc)) from exc
            settings = dict(self._gate_settings)
        if self._directory is not None:
            self.depth.write_lane(settings)
        return settings

    # --- lifecycle ------------------------------------------------------------
    def start(self):
        with self._lock:
            error = self.configuration_error()
            if error:
                raise Ros2LidarError(error)
            if not Path(self.serial_port).exists():
                raise Ros2LidarError('Lidar serial port not found: %s. Check the USB cable or set R1_LIDAR_SERIAL_PORT.' % self.serial_port)
            if self._alive('driver'):
                return self.status()
            self._stop_processes()
            if self._directory is None:
                base = '/dev/shm' if Path('/dev/shm').is_dir() else None
                self._directory = tempfile.TemporaryDirectory(prefix='daikai-lidar-', dir=base)
            self._cache.clear()
            self._error = None
            self._mode = 'off'
            self._map_name = None
            try:
                m = self.mount
                # Launch arguments are parsed as YAML: keep floats explicit (repr).
                self._launch('driver', self._ros2_launch(
                    'lidar.launch.py', serial_port=self.serial_port,
                    **{key: repr(float(m[key])) for key in ('x', 'y', 'z', 'yaw', 'roll')}))
                box = self.self_filter_box()
                self._launch('worker', [self.python, '-m', 'backend.features.lidar_slam.worker', self._directory.name,
                                        '--mount', *[repr(float(m[k])) for k in ('x', 'y', 'yaw', 'roll')],
                                        '--box', *[repr(v) for v in box]])
            except Exception as exc:
                self._stop_processes()
                self._error = str(exc)
                raise Ros2LidarError(str(exc)) from exc
            # Arm only once the processes exist; from here a stale scan stops autonomous motion.
            with self._gate_lock:
                self._armed = True
            return self.status()

    def set_mode(self, mode, map_name=None, initial_pose=(0.0, 0.0, 0.0), auto_localize=True):
        if mode not in MODES:
            raise Ros2LidarError('Unknown mode: %s' % mode)
        with self._lock:
            if not self._alive('driver') or not self._alive('worker'):
                raise Ros2LidarError('Start the lidar first.')
            if mode == 'navigation':
                map_yaml = self.map_path(map_name)
                if not map_yaml.is_file():
                    raise Ros2LidarError('Map not found: %s' % map_name)
            self._terminate('slam')
            self._terminate('depth')
            self._node_crash = None
            self._mode_serial += 1
            self._localization = None
            # Forget the previous mode's map, goal and plan before the next one starts.
            self._request('reset_navigation')
            for name in ('map.json', 'map.png', 'pose.json', 'recorded.json', 'low.pgm'):
                try:
                    self._path(name).unlink()
                except (FileNotFoundError, AttributeError):
                    pass
            self._mode = 'off'
            self._map_name = None
            with self._gate_lock:
                self._zones = []
                self._low = (0, [])
            if mode == 'mapping':
                self._launch_depth('--record')
                self._launch('slam', self._ros2_launch('mapping.launch.py'))
            elif mode == 'navigation':
                x, y, yaw = initial_pose
                zones = self.load_zones(map_name)
                nav_yaml = self._write_nav_map(map_yaml, zones)
                with self._gate_lock:
                    self._zones = zones
                self._launch_depth()
                self._launch('slam', self._ros2_launch(
                    'navigation.launch.py', map=str(map_yaml), nav_map=str(nav_yaml),
                    initial_x=repr(float(x)), initial_y=repr(float(y)), initial_yaw=repr(float(yaw))))
                self._map_name = map_name
            self._mode = mode
            if mode == 'navigation' and auto_localize:
                serial = self._mode_serial
                self._localization = {'state': 'waiting', 'auto': True, 'serial': serial,
                                      'map_name': map_name}
                threading.Thread(target=self._auto_localize_when_ready, args=(serial,),
                                 name='lidar-auto-localize', daemon=True).start()
            return self.status()

    def _launch_depth(self, *options):
        self.depth.prepare(self._gate_settings)
        self._launch('depth', [self.python, '-m', 'backend.features.robot_navigation.depth_worker',
                               self._directory.name, '--box', *[repr(v) for v in self.self_filter_box()], *options])

    AUTO_LOCALIZE_WAIT_S = 60.0
    STOP_SETTLE_S = 2.0      # the R1 still coasts and steps after the final zero command

    def localize_after_stop(self):
        """Localize once after a reached goal or Stop navigation. Returns at once; never moves the robot.

        The state is 'waiting' from here on, so a new goal is refused until the
        pose is settled.
        """
        with self._lock:
            if self._mode != 'navigation' or self.localizing():
                return
            serial = self._mode_serial
            self._localization = {'state': 'waiting', 'auto': True, 'after_stop': True,
                                  'serial': serial, 'map_name': self._map_name}
        threading.Thread(target=self._auto_localize_when_ready, args=(serial, self.STOP_SETTLE_S),
                         name='lidar-stop-localize', daemon=True).start()

    def _auto_localize_when_ready(self, serial, settle=0.0):
        """Localize once after a map is loaded or navigation ends, when amcl has a pose.

        No retry: a poor or ambiguous fit is reported and the pose is left to
        the user (Auto localize button or Set initial pose).
        """
        time.sleep(settle)
        deadline = time.monotonic() + self.AUTO_LOCALIZE_WAIT_S
        while True:
            if self._mode_serial != serial:
                return
            pose = self._read_json('pose.json')
            scan, age = self.scan()
            updated = pose.get('updated_at')
            if (isinstance(updated, (int, float)) and time.monotonic() - updated <= 1.0
                    and scan is not None and age is not None and 0 <= age <= 0.5):
                break
            if time.monotonic() > deadline:
                self._record_localization(serial, {'state': 'failed', 'auto': True,
                                                   'reason': 'Nav2 did not report a pose within %d s.'
                                                   % self.AUTO_LOCALIZE_WAIT_S})
                return
            time.sleep(0.25)
        current = self._localization or {}
        if current.get('serial') == serial and current.get('state') in ('running', 'ok'):
            return  # the user already localized on this map
        try:
            self.auto_localize(serial=serial, auto=True)
        except Ros2LidarError:
            pass  # recorded in self._localization by auto_localize

    def _record_localization(self, serial, value):
        with self._lock:
            if serial is None or serial == self._mode_serial:
                self._localization = dict(value, serial=self._mode_serial, map_name=self._map_name,
                                          at=time.time())

    def localizing(self):
        state = (self._localization or {}).get('state')
        return state in ('waiting', 'running')

    def stop(self):
        with self._lock:
            self._mode_serial += 1
            self._localization = None
            self._node_crash = None
            with self._gate_lock:
                self._armed = False
                self._last_gate = None
                self._zones = []
                self._low = (0, [])
            self._stop_processes()
            if self._directory is not None:
                self._directory.cleanup()
                self._directory = None
            self._cache.clear()
            self._mode = 'off'
            self._map_name = None
            self._error = None
            return self.status()

    def _stop_processes(self):
        for name in ('slam', 'depth', 'worker', 'driver'):
            self._terminate(name)

    def shutdown(self):
        try:
            self.stop()
        finally:
            self._launcher.shutdown()

    def self_filter_box(self):
        """Robot box (front, rear, half width) whose returns are dropped from /scan_filtered."""
        values = os.getenv('R1_LIDAR_SELF_BOX', '')
        try:
            box = tuple(float(v) for v in values.split(',')) if values else ()
        except ValueError:
            box = ()
        if len(box) != 3 or not all(math.isfinite(v) and 0 < v <= 1.5 for v in box):
            d = lidar_gate.DEFAULT_SETTINGS
            box = tuple(round(d[key] + SELF_FILTER_MARGIN, 3)
                        for key in ('footprint_front_m', 'footprint_rear_m', 'footprint_half_width_m'))
        return box

    # --- maps -----------------------------------------------------------------
    def map_path(self, name):
        if not isinstance(name, str) or not MAP_NAME.match(name):
            raise Ros2LidarError('Map names use 1-40 letters, digits, "-" or "_".')
        return self.maps_directory / ('%s.yaml' % name)

    def list_maps(self):
        if not self.maps_directory.is_dir():
            return []
        return sorted(path.stem for path in self.maps_directory.glob('*.yaml') if MAP_NAME.match(path.stem))

    def save_map(self, name):
        path = self.map_path(name)
        with self._lock:
            if self._mode != 'mapping':
                raise Ros2LidarError('Start mapping before saving a map.')
            self.maps_directory.mkdir(parents=True, exist_ok=True)
            result = self._request('save_map', timeout=10.0, path=str(path))
            warning, count = None, 0
            try:
                count = self._save_recorded(name)
            except (Ros2LidarError, OSError, ValueError) as exc:
                warning = 'The lidar map is saved, but without low obstacles: %s' % exc
        return {'name': name, 'width': result.get('width'), 'height': result.get('height'), 'maps': self.list_maps(),
                'low_obstacle_cells': count, 'warning': warning}

    # --- low obstacles recorded by the D415 -----------------------------------
    def low_path(self, name):
        return self.map_path(name).with_suffix('.low.pgm')

    def _save_recorded(self, name):
        """Store what the D415 recorded beside the map just saved; returns the number of cells."""
        # A map saved again under the same name has a new frame: never keep the old layer.
        self._write_low(name, None)
        points = self._read_json('recorded.json').get('points') or []
        if not points:
            return 0
        data = map_files.read_map(self.map_path(name))
        if abs(data['origin'][2]) > 1e-6:
            raise Ros2LidarError('the map has a rotated origin.')
        mask = low_obstacles.layer(points, data['pixels'], data['resolution'], *data['origin'][:2])
        self._write_low(name, mask)
        return int(np.count_nonzero(mask))

    def _write_low(self, name, mask):
        path = self.low_path(name)
        if mask is not None and mask.any():
            low_obstacles.write_layer(path, mask)
        elif path.is_file():
            path.unlink()

    def _load_low(self, name, shape):
        try:
            return low_obstacles.read_layer(self.low_path(name), shape)
        except (OSError, ValueError) as exc:
            raise Ros2LidarError('Low obstacles of %s are unreadable: %s' % (name, exc)) from exc

    def set_low_obstacles(self, name, mask):
        """Save a map's edited low obstacles; on the active map they apply at once."""
        detail = self.map_detail(name)
        if mask.shape != (detail['height'], detail['width']):
            raise Ros2LidarError('The low obstacles have a different size from %s.' % name)
        with self._lock:
            self._write_low(name, mask)
            active, warning = self._reload_active(name)
        return {'name': name, 'low_obstacle_cells': int(np.count_nonzero(mask)), 'active': active,
                'warning': warning and 'Low obstacles saved, but the planner map was not reloaded: %s' % warning}

    def _reload_active(self, name):
        """(active, error text): give Nav2 the changed planner map when `name` is in use."""
        if self._mode != 'navigation' or self._map_name != name:
            return False, None
        try:
            nav_yaml = self._write_nav_map(self.map_path(name), self.load_zones(name))
            self._request('reload_nav_map', path=str(nav_yaml))
        except (Ros2LidarError, OSError, ValueError) as exc:
            return True, str(exc)
        return True, None

    def low_obstacle_points(self):
        """Map positions for the page: the recording so far, or the layer of the map in use."""
        if self._mode == 'mapping':
            recorded = self._read_json('recorded.json')
            return {'version': recorded.get('version', 0), 'points': recorded.get('points') or []}
        with self._gate_lock:
            version, points = self._low
        return {'version': version, 'points': points}

    # --- map editing and keep-out zones -------------------------------------------
    def zones_path(self, name):
        return self.map_path(name).with_suffix('.zones.json')

    def load_zones(self, name):
        path = self.zones_path(name)
        if not path.is_file():
            return []
        try:
            return keepout.normalize_zones(json.loads(path.read_text()).get('zones', []))
        except (OSError, ValueError, AttributeError) as exc:
            raise Ros2LidarError('Keep-out zones of %s are unreadable: %s' % (name, exc)) from exc

    def _write_zones(self, name, zones):
        path = self.zones_path(name)
        tmp = path.with_name('.%s.tmp' % path.name)
        tmp.write_text(json.dumps({'zones': zones}, indent=1))
        os.replace(str(tmp), str(path))

    def _write_nav_map(self, map_yaml, zones):
        """Planner map: the saved map with low obstacles and keep-out zones painted as walls."""
        try:
            data = map_files.read_map(map_yaml)
        except (OSError, ValueError) as exc:
            raise Ros2LidarError('Map %s is unreadable: %s' % (Path(map_yaml).stem, exc)) from exc
        if zones and abs(data['origin'][2]) > 1e-6:
            raise Ros2LidarError('Keep-out zones need a map without a rotated origin.')
        with self._gate_lock:
            grow = keepout.planner_grow(self._gate_settings)
        place = (data['resolution'], data['origin'][0], data['origin'][1])
        low = self._load_low(Path(map_yaml).stem, data['pixels'].shape)
        pixels = keepout.compose(data['pixels'], *place, zones, grow)
        pixels[low] = map_files.OCCUPIED
        nav_yaml = self._path('nav_map.yaml')
        map_files.write_map(nav_yaml, pixels, data['resolution'], data['origin'])
        low_obstacles.write_layer(self._path('low.pgm'), low)      # known obstacles for the detour check
        with self._gate_lock:
            self._low = (time.time_ns() // 1000000, np.round(low_obstacles.layer_points(low, *place), 3).tolist())
        return nav_yaml

    def map_detail(self, name):
        path = self.map_path(name)
        if not path.is_file():
            raise Ros2LidarError('Map not found: %s' % name)
        try:
            data = map_files.read_map(path)
        except (OSError, ValueError) as exc:
            raise Ros2LidarError('Map %s is unreadable: %s' % (name, exc)) from exc
        return {'name': name, 'width': data['width'], 'height': data['height'],
                'resolution': data['resolution'], 'origin_x': data['origin'][0],
                'origin_y': data['origin'][1], 'origin_yaw': data['origin'][2],
                'pixels': data['pixels'], 'low_obstacles': self._load_low(name, data['pixels'].shape),
                'zones': self.load_zones(name)}

    def save_map_as(self, source, new_name, pixels, zones=None, low=None):
        """Save an edited copy of `source` as a new map; `source` is never changed."""
        target = self.map_path(new_name)
        detail = self.map_detail(source)
        if target.exists():
            raise Ros2LidarError('A map named %s already exists; choose a new name.' % new_name)
        low = detail['low_obstacles'] if low is None else low
        if pixels.shape != (detail['height'], detail['width']) or low.shape != pixels.shape:
            raise Ros2LidarError('The edited map has a different size from %s.' % source)
        try:
            zones = detail['zones'] if zones is None else keepout.normalize_zones(zones)
        except keepout.KeepoutError as exc:
            raise Ros2LidarError(str(exc)) from exc
        self.maps_directory.mkdir(parents=True, exist_ok=True)
        map_files.write_map(target, pixels, detail['resolution'],
                            (detail['origin_x'], detail['origin_y'], detail['origin_yaw']))
        self._write_low(new_name, low)
        if zones:
            self._write_zones(new_name, zones)
        return {'name': new_name, 'maps': self.list_maps()}

    def set_zones(self, name, zones):
        """Save a map's keep-out zones; on the active map they apply at once."""
        if not self.map_path(name).is_file():
            raise Ros2LidarError('Map not found: %s' % name)
        try:
            zones = keepout.normalize_zones(zones)
        except keepout.KeepoutError as exc:
            raise Ros2LidarError(str(exc)) from exc
        with self._lock:
            self._write_zones(name, zones)
            if self._mode == 'navigation' and self._map_name == name:
                # The Hub gate applies the new zones immediately; Nav2's planner
                # map follows once map_server has reloaded it.
                with self._gate_lock:
                    self._zones = zones
            active, warning = self._reload_active(name)
        return {'name': name, 'zones': zones, 'active': active, 'warning': warning and
                'Zones saved and enforced by the Hub, but the planner map was not reloaded: %s' % warning}

    def delete_map(self, name):
        path = self.map_path(name)
        with self._lock:
            if self._map_name == name and self._mode == 'navigation':
                raise Ros2LidarError('Stop navigation on %s before deleting it.' % name)
            if not path.is_file():
                raise Ros2LidarError('Map not found: %s' % name)
            image = None
            try:
                image = map_files.read_yaml(path)['image']
            except (OSError, ValueError):
                pass
            path.unlink()
            for extra in ([path.parent / image] if image and '/' not in image else []) + [
                    self.zones_path(name), self.low_path(name)]:
                try:
                    extra.unlink()
                except FileNotFoundError:
                    pass
        return {'maps': self.list_maps()}

    def map_png(self):
        path = self._path('map.png')
        return path if path is not None and path.is_file() else None

    # --- navigation helpers ---------------------------------------------------
    def goal_in_zone(self, x, y, yaw):
        with self._gate_lock:
            zones = list(self._zones)
            settings = dict(self._gate_settings)
        return bool(zones) and keepout.footprint_violation(
            float(x), float(y), float(yaw), zones, keepout.body_points(settings)) > 0

    def goal_on_low_obstacle(self, x, y):
        with self._gate_lock:
            points = self._low[1]
            half = min(self._gate_settings[key] for key in (
                'footprint_front_m', 'footprint_rear_m', 'footprint_half_width_m'))
        return any(math.hypot(px - x, py - y) < half for px, py in points)

    def send_goal(self, x, y, yaw):
        with self._lock:
            if self._mode != 'navigation':
                raise Ros2LidarError('Select a saved map and start navigation first.')
        if self.goal_in_zone(x, y, yaw):
            raise Ros2LidarError('The goal is inside a keep-out zone; pick another goal.')
        if self.goal_on_low_obstacle(x, y):
            raise Ros2LidarError('The goal is on a recorded low obstacle; pick another goal, or erase the obstacle '
                                 'in the map editor if it is gone.')
        return self._request('goal', x=float(x), y=float(y), yaw=float(yaw))

    def plan_path(self, points, yaw=None):
        """Checked path from the robot through the drawn points. Sends nothing.

        Raises drawn_path.PathError when the path is refused.
        """
        with self._lock:
            if self._mode != 'navigation' or not self._map_name:
                raise Ros2LidarError('Select a saved map and start navigation first.')
            map_yaml = self.map_path(self._map_name)
        with self._gate_lock:
            zones = list(self._zones)
            settings = dict(self._gate_settings)
        pose = self.map_pose(1.0)
        if pose is None:
            raise Ros2LidarError('Robot pose on the map is not available yet. Set the initial pose.')
        try:
            data = map_files.read_map(map_yaml)
        except (OSError, ValueError) as exc:
            raise Ros2LidarError('Map %s is unreadable: %s' % (map_yaml.stem, exc)) from exc
        if abs(data['origin'][2]) > 1e-6:
            raise Ros2LidarError('Drawn paths need a map without a rotated origin.')
        place = (data['resolution'], data['origin'][0], data['origin'][1])
        pixels = keepout.compose(data['pixels'], *place, zones)
        pixels[self._load_low(map_yaml.stem, pixels.shape)] = map_files.OCCUPIED
        return drawn_path.build((pose['x'], pose['y']), points, yaw, pixels, *place,
                                drawn_path.body_clearance(settings))

    def send_path(self, points, yaw=None):
        """Plan again from the current pose and hand the path to Nav2's controller."""
        path = self.plan_path(points, yaw)
        self._request('path', poses=path['poses'])
        return path

    def cancel_goal(self):
        if self._directory is None or not self._alive('worker'):
            return None
        return self._request('cancel')

    def set_initial_pose(self, x, y, yaw):
        with self._lock:
            if self._mode != 'navigation':
                raise Ros2LidarError('Start navigation on a saved map first.')
        return self._request('initial_pose', x=float(x), y=float(y), yaw=float(yaw))

    def auto_localize(self, timeout=30.0, serial=None, auto=False):
        """Match the newest scan to the active map and set amcl's initial pose.

        The search runs in a separate short-lived process (backend.features.lidar_slam.scan_matching)
        so its CPU work stays out of the Unitree backend process. The pose is
        set only when the match is good and unambiguous.
        """
        if not self._localize_lock.acquire(blocking=False):
            raise Ros2LidarError('Auto localize is already running.')
        try:
            with self._lock:
                if self._mode != 'navigation' or not self._map_name:
                    raise Ros2LidarError('Start navigation on a saved map first.')
                if serial is None:
                    serial = self._mode_serial
                elif serial != self._mode_serial:
                    raise Ros2LidarError('The map changed; localization skipped.')
                map_yaml = self.map_path(self._map_name)
                directory = self._path('')
            self._record_localization(serial, {'state': 'running', 'auto': auto})
            result = self._match_and_set(map_yaml, directory, serial, timeout)
            self._record_localization(serial, dict(result, state='ok', auto=auto))
            return result
        except Ros2LidarError as exc:
            self._record_localization(serial, {'state': 'failed', 'auto': auto, 'reason': str(exc)})
            raise
        finally:
            self._localize_lock.release()

    def _match_and_set(self, map_yaml, directory, serial, timeout):
        scan, age = self.scan()
        if scan is None or age is None or not 0 <= age <= 0.5:
            raise Ros2LidarError('Lidar scan is not fresh.')
        frozen = directory / 'localize_scan.json'
        frozen.write_text(json.dumps({'points': scan.get('points') or []}))
        env = {key: value for key, value in os.environ.items()
               if key not in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV')}
        env.update(PYTHONNOUSERSITE='1', OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='2')
        try:
            process = subprocess.run(
                [self.python, '-m', 'backend.features.lidar_slam.scan_matching', str(map_yaml), str(frozen)],
                cwd=str(REPOSITORY), env=env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise Ros2LidarError('Auto localize took too long; set the pose by hand.') from exc
        try:
            result = json.loads(process.stdout.strip().splitlines()[-1])
        except (IndexError, ValueError) as exc:
            raise Ros2LidarError('Auto localize failed: %s' % (process.stderr.strip()[-300:] or 'no output')) from exc
        if not result.get('ok'):
            raise Ros2LidarError(result.get('reason') or 'Auto localize found no reliable pose.')
        if serial != self._mode_serial:
            raise Ros2LidarError('The map changed; localization skipped.')
        self.set_initial_pose(result['x'], result['y'], result['yaw'])
        return result

    def record_imu(self, heading):
        """Hand one IMU heading (rad) to the worker's odometry.

        Called from the 20 Hz telemetry thread: takes no lifecycle lock and sends
        nothing. The position is held while a session commands no translation.
        """
        now = time.monotonic()
        sent = self.sent_velocity()
        if sent is None or sent[0] or sent[1]:
            self._translated_at = now
        self._imu_rows.append((round(now, 4), round(heading, 5), now - self._translated_at > COAST_S))
        directory = self._directory
        if directory is None:
            return
        try:
            path = Path(directory.name) / 'imu.json'
            tmp = path.with_name('.imu.json.tmp')
            tmp.write_text(json.dumps({'rows': list(self._imu_rows)}, separators=(',', ':')))
            os.replace(str(tmp), str(path))
        except OSError:            # directory just removed at shutdown
            pass

    def navigation_active(self):
        """Lock-free check for the 20 Hz navigation loop."""
        return (self._mode == 'navigation' and self._alive('driver') and self._alive('worker')
                and self._alive('slam') and self._alive('depth') and self._node_crash is None)

    def navigation(self):
        nav = self._read_json('nav.json')
        command = nav.get('cmd_vel')
        if isinstance(command, dict) and isinstance(command.get('received_at'), (int, float)):
            command = dict(command, age_s=round(time.monotonic() - command['received_at'], 3))
        return dict(nav, cmd_vel=command)

    # --- status ---------------------------------------------------------------
    def status(self, include_points=False):
        with self._lock:
            now = time.monotonic()
            processes = {name: self._alive(name) for name in ('driver', 'worker', 'slam', 'depth')}
            error = self._error
            for name, process in self._processes.items():
                if process.poll() is not None:
                    error = '%s exited (%s). Check the log on the Lidar & SLAM page.' % (name, process.returncode)
            crash = dict(self._node_crash) if self._node_crash else None
            if crash and not error:
                error = ('ROS node %s crashed (exit code %d); the robot pose is no longer updated. '
                         'Press %s.' % (crash['node'], crash['exit_code'],
                                              'Reload map' if self._mode == 'navigation' else 'Start mapping again'))
            mode, map_name = self._mode, self._map_name
            logs = list(self._logs)
            localization = dict(self._localization) if self._localization else None
        with self._gate_lock:
            last_gate = dict(self._last_gate) if self._last_gate else None
            settings = dict(self._gate_settings)
            zones = list(self._zones)
        if last_gate:
            last_gate['age_s'] = round(now - last_gate.pop('at'), 2)
        low = self.low_obstacle_points()
        scan, age = self.scan()
        pose = self._read_json('pose.json')
        if pose.get('updated_at') is not None:
            pose = dict(pose, age_s=round(now - pose['updated_at'], 2))
        result = {
            'configured': self.configuration_error() is None,
            'configuration_error': self.configuration_error(),
            'serial_port': self.serial_port, 'serial_present': Path(self.serial_port).exists(),
            'mount': dict(self.mount),
            'running': processes['driver'] and processes['worker'],
            'processes': processes, 'mode': mode, 'map_name': map_name, 'maps': self.list_maps(),
            'scan': None if scan is None else {
                'age_s': round(age, 3), 'hz': scan.get('hz'), 'raw_points': scan.get('raw_points'),
                'self_points': scan.get('self_points'), 'self_filter_box': list(self.self_filter_box()),
                'binned_points': len(scan.get('points') or [])},
            'gate': dict(self.gate_state(), settings=settings, last=last_gate),
            'depth': self.depth.status(settings, include_points),
            'pose': pose or None,
            'odometry': self._read_json('worker.json').get('odometry'),
            'map': self._read_json('map.json') or None,
            'navigation': self.navigation(),
            'localization': localization,
            'zones': zones,
            'low_obstacles': {'version': low['version'], 'cells': len(low['points'])},
            'node_crash': crash,
            'error': error, 'output': logs[-25:],
        }
        if include_points and scan is not None:
            result['points'] = scan.get('points', [])
        return result

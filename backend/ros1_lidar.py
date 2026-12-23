"""Manage the ROS1 Noetic lidar, SLAM and navigation processes.

ROS1 runs in separate subprocesses with the Noetic environment; the Unitree
backend process never imports rospy. Data comes back through the latest-sample
files written by backend/ros1_worker.py.

The lidar gate (backend/lidar_gate.py) limits autonomous velocity commands
only. It is armed while the user keeps the lidar started: a stale scan, a
crashed driver or a missing worker then stops autonomous motion instead of
letting it run unchecked.
"""
import json
import math
import os
import re
import signal
import socket
import subprocess
import tempfile
import threading
import time
import uuid
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from backend import lidar_gate

REPOSITORY = Path(__file__).resolve().parents[1]
LAUNCH_DIRECTORY = Path(__file__).resolve().parent / 'ros1'
MAP_NAME = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
MODES = ('off', 'mapping', 'navigation')
# Environment variables of ROS2 or the Unitree process that must not reach ROS1.
CLEARED = ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'RMW_IMPLEMENTATION', 'ROS_VERSION',
           'ROS_DISTRO', 'ROS_PYTHON_VERSION', 'ROS_LOCALHOST_ONLY', 'ROS_DOMAIN_ID',
           'PYTHONPATH', 'PYTHONHOME', 'CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH',
           'CYCLONEDDS_URI', 'LD_LIBRARY_PATH', 'VIRTUAL_ENV')


class Ros1LidarError(RuntimeError):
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


class Ros1LidarService:
    def __init__(self, maps_directory=None):
        self._lock = threading.RLock()
        # The gate runs inside the 20 Hz command loop: it only takes this short
        # lock, never the lifecycle lock held while processes start or stop.
        self._gate_lock = threading.Lock()
        self._launcher = ThreadPoolExecutor(max_workers=1, thread_name_prefix='ros1-launcher')
        self._processes = {}
        self._logs = deque(maxlen=60)
        self._directory = None
        self._armed = False
        self._mode = 'off'
        self._map_name = None
        self._error = None
        self._gate_settings = dict(lidar_gate.DEFAULT_SETTINGS)
        self._last_gate = None
        self._cache = {}
        self.python = os.getenv('R1_ROS1_PYTHON', '/usr/bin/python3')
        self.noetic = Path(os.getenv('R1_ROS1_PREFIX', '/opt/ros/noetic'))
        self.workspace = Path(os.path.expanduser(os.getenv('R1_ROS1_WS', '~/ros1_ws')))
        self.master_port = int(os.getenv('R1_ROS1_MASTER_PORT', '11411'))
        self.serial_port = os.getenv('R1_LIDAR_SERIAL_PORT') or default_serial_port()
        self.mount = {
            'x': env_float('R1_LIDAR_X', 0.0), 'y': env_float('R1_LIDAR_Y', 0.0),
            'z': env_float('R1_LIDAR_Z', 1.30), 'yaw': env_float('R1_LIDAR_YAW', 0.0),
            'roll': env_float('R1_LIDAR_ROLL', 0.0),
        }
        self.maps_directory = Path(maps_directory or os.getenv('R1_MAPS_DIR', str(REPOSITORY / 'data/maps')))

    # --- configuration --------------------------------------------------------
    def configuration_error(self):
        if not Path(self.python).is_file():
            return 'ROS1 Python not found: ' + self.python
        if not (self.noetic / 'setup.bash').is_file():
            return 'ROS1 Noetic not found at %s. Set R1_ROS1_PREFIX.' % self.noetic
        if not (self.workspace / 'devel/setup.bash').is_file():
            return 'ROS1 workspace not built: run deploy/ros1/setup_ros1_ws.sh (%s).' % self.workspace
        return None

    def _environment(self):
        env = os.environ.copy()
        for key in CLEARED:
            env.pop(key, None)
        env['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % self.master_port
        env['ROS_IP'] = '127.0.0.1'
        env['ROS_HOME'] = str(Path(tempfile.gettempdir()) / ('daikai-ros1-%d' % os.getuid()))
        env['PYTHONNOUSERSITE'] = '1'
        env['PYTHONUNBUFFERED'] = '1'
        return env

    def _shell(self, command):
        """Run `command` with Noetic and the workspace sourced, ROS2 left out."""
        script = 'source %s/setup.bash && source %s/devel/setup.bash && exec %s' % (
            self.noetic, self.workspace, command)
        return ['/bin/bash', '-c', script]

    def _launch(self, name, command):
        guarded = [self.python, '-m', 'backend.process_guard', str(os.getpid()), *command]
        # The parent-death signal follows the spawning thread; keep it alive.
        process = self._launcher.submit(
            subprocess.Popen, guarded, env=self._environment(), cwd=str(REPOSITORY),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True, text=True,
        ).result()
        self._processes[name] = process

        def output():
            for line in process.stdout:
                self._logs.append('%s: %s' % (name, line.rstrip()[:600]))
            process.stdout.close()
        threading.Thread(target=output, name='ros1-%s-log' % name, daemon=True).start()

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

    def _wait_master(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self._alive('master'):
                raise Ros1LidarError('roscore exited. Check the ROS1 log.')
            try:
                with socket.create_connection(('127.0.0.1', self.master_port), timeout=0.3):
                    return
            except OSError:
                time.sleep(0.2)
        raise Ros1LidarError('roscore did not start within %.0f s.' % timeout)

    # --- IPC files ------------------------------------------------------------
    def _path(self, name):
        return None if self._directory is None else Path(self._directory.name) / name

    def _read_json(self, name):
        path = self._path(name)
        if path is None:
            return {}
        try:
            mtime = path.stat().st_mtime_ns
            cached = self._cache.get(name)
            if cached and cached[0] == mtime:
                return cached[1]
            value = json.loads(path.read_text())
        except (OSError, ValueError):
            return {}
        self._cache[name] = (mtime, value)
        return value

    def _request(self, kind, timeout=5.0, **values):
        if self._directory is None or not self._alive('worker'):
            raise Ros1LidarError('Start the lidar first.')
        request_id = uuid.uuid4().hex
        requests = self._path('requests')
        tmp = requests / ('.%s.tmp' % request_id)
        tmp.write_text(json.dumps(dict(values, id=request_id, type=kind)))
        os.replace(tmp, requests / ('%d-%s.json' % (time.time_ns(), request_id)))
        ack = self._path('acks') / ('%s.json' % request_id)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                result = json.loads(ack.read_text())
            except (OSError, ValueError):
                time.sleep(0.05)
                continue
            ack.unlink()
            if not result.get('ok'):
                raise Ros1LidarError(result.get('error') or 'ROS1 request failed.')
            return result
        # Unknown outcome: report it; the caller must check status, not retry.
        raise Ros1LidarError('No answer from the ROS1 bridge for %s; check the status before retrying.' % kind)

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
        """Velocity filter for RobotControlService.stream_velocity (autonomous modes only)."""
        with self._gate_lock:
            if not self._armed or not self._gate_settings['enabled']:
                return desired
        state = self.gate_state()
        if not state['fresh']:
            result, reasons = (0.0, 0.0, 0.0), ['lidar data stale']
        else:
            result, reasons = lidar_gate.apply(desired, state['directions'])
        with self._gate_lock:
            self._last_gate = {'at': time.monotonic(), 'requested': list(desired),
                               'allowed': list(result), 'blocked': reasons}
        return result

    def set_gate_settings(self, values):
        with self._gate_lock:
            try:
                self._gate_settings = lidar_gate.validate_settings(values, self._gate_settings)
            except ValueError as exc:
                raise Ros1LidarError(str(exc)) from exc
            return dict(self._gate_settings)

    # --- lifecycle ------------------------------------------------------------
    def start(self):
        with self._lock:
            error = self.configuration_error()
            if error:
                raise Ros1LidarError(error)
            if not Path(self.serial_port).exists():
                raise Ros1LidarError('Lidar serial port not found: %s. Check the USB cable or set R1_LIDAR_SERIAL_PORT.' % self.serial_port)
            if self._alive('driver'):
                return self.status()
            self._stop_processes()
            if self._directory is None:
                base = '/dev/shm' if Path('/dev/shm').is_dir() else None
                self._directory = tempfile.TemporaryDirectory(prefix='daikai-ros1-', dir=base)
            self._cache.clear()
            self._error = None
            self._mode = 'off'
            self._map_name = None
            try:
                self._launch('master', self._shell('roscore -p %d' % self.master_port))
                self._wait_master()
                m = self.mount
                self._launch('driver', self._shell(
                    'roslaunch --wait %s serial_port:=%s x:=%s y:=%s z:=%s yaw:=%s roll:=%s' % (
                        LAUNCH_DIRECTORY / 'lidar.launch', self.serial_port,
                        m['x'], m['y'], m['z'], m['yaw'], m['roll'])))
                self._launch('worker', self._shell('%s -m backend.ros1_worker %s' % (
                    self.python, self._directory.name)))
            except Exception as exc:
                self._stop_processes()
                self._error = str(exc)
                raise Ros1LidarError(str(exc)) from exc
            # Arm only once the processes exist; from here a stale scan stops autonomous motion.
            with self._gate_lock:
                self._armed = True
            return self.status()

    def set_mode(self, mode, map_name=None, initial_pose=(0.0, 0.0, 0.0)):
        if mode not in MODES:
            raise Ros1LidarError('Unknown mode: %s' % mode)
        with self._lock:
            if not self._alive('driver') or not self._alive('worker'):
                raise Ros1LidarError('Start the lidar first.')
            if mode == 'navigation':
                map_yaml = self.map_path(map_name)
                if not map_yaml.is_file():
                    raise Ros1LidarError('Map not found: %s' % map_name)
            self._terminate('slam')
            if self._mode == 'navigation':
                self._request('unload_map')
            self._mode = 'off'
            self._map_name = None
            if mode == 'mapping':
                self._launch('slam', self._shell('roslaunch --wait %s' % (LAUNCH_DIRECTORY / 'mapping.launch')))
            elif mode == 'navigation':
                self._request('load_map', path=str(map_yaml))
                x, y, yaw = initial_pose
                self._launch('slam', self._shell('roslaunch --wait %s initial_x:=%s initial_y:=%s initial_yaw:=%s' % (
                    LAUNCH_DIRECTORY / 'navigation.launch', float(x), float(y), float(yaw))))
                self._map_name = map_name
            self._mode = mode
            return self.status()

    def stop(self):
        with self._lock:
            with self._gate_lock:
                self._armed = False
                self._last_gate = None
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
        for name in ('slam', 'worker', 'driver', 'master'):
            self._terminate(name)

    def shutdown(self):
        try:
            self.stop()
        finally:
            self._launcher.shutdown()

    # --- maps -----------------------------------------------------------------
    def map_path(self, name):
        if not isinstance(name, str) or not MAP_NAME.match(name):
            raise Ros1LidarError('Map names use 1-40 letters, digits, "-" or "_".')
        return self.maps_directory / ('%s.yaml' % name)

    def list_maps(self):
        if not self.maps_directory.is_dir():
            return []
        return sorted(path.stem for path in self.maps_directory.glob('*.yaml') if MAP_NAME.match(path.stem))

    def save_map(self, name):
        path = self.map_path(name)
        with self._lock:
            if self._mode != 'mapping':
                raise Ros1LidarError('Start mapping before saving a map.')
            self.maps_directory.mkdir(parents=True, exist_ok=True)
            result = self._request('save_map', timeout=10.0, path=str(path))
        return {'name': name, 'width': result.get('width'), 'height': result.get('height'), 'maps': self.list_maps()}

    def map_png(self):
        path = self._path('map.png')
        return path if path is not None and path.is_file() else None

    # --- navigation helpers ---------------------------------------------------
    def send_goal(self, x, y, yaw):
        with self._lock:
            if self._mode != 'navigation':
                raise Ros1LidarError('Select a saved map and start navigation first.')
        return self._request('goal', x=float(x), y=float(y), yaw=float(yaw))

    def cancel_goal(self):
        if self._directory is None or not self._alive('worker'):
            return None
        return self._request('cancel')

    def set_initial_pose(self, x, y, yaw):
        with self._lock:
            if self._mode != 'navigation':
                raise Ros1LidarError('Start navigation on a saved map first.')
        return self._request('initial_pose', x=float(x), y=float(y), yaw=float(yaw))

    def navigation_active(self):
        """Lock-free check for the 20 Hz navigation loop."""
        return (self._mode == 'navigation' and self._alive('driver') and self._alive('worker')
                and self._alive('slam'))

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
            processes = {name: self._alive(name) for name in ('master', 'driver', 'worker', 'slam')}
            error = self._error
            for name, process in self._processes.items():
                if process.poll() is not None:
                    error = '%s exited (%s). Check the ROS1 log below.' % (name, process.returncode)
            mode, map_name = self._mode, self._map_name
            logs = list(self._logs)
        with self._gate_lock:
            last_gate = dict(self._last_gate) if self._last_gate else None
            settings = dict(self._gate_settings)
        if last_gate:
            last_gate['age_s'] = round(now - last_gate.pop('at'), 2)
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
                'binned_points': len(scan.get('points') or [])},
            'gate': dict(self.gate_state(), settings=settings, last=last_gate),
            'pose': pose or None,
            'map': self._read_json('map.json') or None,
            'navigation': self.navigation(),
            'error': error, 'output': logs[-25:],
        }
        if include_points and scan is not None:
            result['points'] = scan.get('points', [])
        return result

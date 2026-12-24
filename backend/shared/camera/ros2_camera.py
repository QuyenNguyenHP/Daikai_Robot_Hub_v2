"""Manage ROS camera/perception processes and bounded latest-frame IPC.

ROS runs in its system Python, separate from the Jetson SDK/CUDA interpreter.
Only native RGB + aligned depth enter the existing shared vision pipeline.
The driver publishes the remaining sensor streams directly to ROS consumers.
"""
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from backend.core.paths import PROJECT_ROOT
from backend.infrastructure.ros2.runtime import ros_environment, ros_prefix


class Ros2CameraError(RuntimeError):
    pass


TOPICS = {
    'color': '/camera/color/image_raw',
    'color_info': '/camera/color/camera_info',
    'depth': '/camera/depth/image_rect_raw',
    'depth_info': '/camera/depth/camera_info',
    'aligned_depth': '/camera/aligned_depth_to_color/image_raw',
    'aligned_depth_info': '/camera/aligned_depth_to_color/camera_info',
    'infra1': '/camera/infra1/image_rect_raw',
    'infra2': '/camera/infra2/image_rect_raw',
    'infra1_info': '/camera/infra1/camera_info',
    'infra2_info': '/camera/infra2/camera_info',
    'color_metadata': '/camera/color/metadata',
    'depth_metadata': '/camera/depth/metadata',
    'infra1_metadata': '/camera/infra1/metadata',
    'infra2_metadata': '/camera/infra2/metadata',
    'extrinsics': '/camera/extrinsics/depth_to_color',
    'tf': '/tf',
    'tf_static': '/tf_static',
    'points': '/camera/depth/color/points',
    'gesture': '/hand_gesture/result',
    'gesture_image': '/hand_gesture/image',
}

CAMERA_PROFILES = {
    'rgb_depth': (15, True),
    'rgb_depth_30': (30, True),
    'hand_rgb': (30, False),
}


class Ros2CameraService:
    def __init__(self):
        self._lock = threading.RLock()
        self._launcher = ThreadPoolExecutor(max_workers=1, thread_name_prefix='ros2-launcher')
        self._processes = {}
        self._logs = deque(maxlen=40)
        self._directory = None
        self._users = set()
        self._error = None
        self._external = False
        self._fps = 15
        self._profile = 'rgb_depth'
        self.python = os.getenv('R1_ROS_PYTHON', '/usr/bin/python3')
        reference = Path(os.getenv('R1_ROS_REFERENCE', '/home/daikai/r1-autonav-project/v2'))
        self.gesture_python = os.getenv('R1_GESTURE_PYTHON', str(reference / '.venv-gesture/bin/python'))
        self.gesture_model = os.getenv('R1_GESTURE_MODEL', str(reference / 'models/gesture_recognizer.task'))

    def _alive(self, name):
        process = self._processes.get(name)
        return process is not None and process.poll() is None

    def _read_json(self, name):
        if self._directory is None:
            return {}
        try:
            return json.loads((Path(self._directory.name) / name).read_text())
        except (OSError, ValueError):
            return {}

    def configuration_error(self):
        if not Path(self.python).is_file():
            return 'ROS Python not found: ' + self.python
        prefix = ros_prefix()
        if not (prefix / 'share/rclpy').is_dir():
            return 'ROS2 rclpy is not installed at ' + str(prefix)
        return None

    def status(self):
        with self._lock:
            bridge = self._read_json('status.json')
            frame_status = self._read_json('frame_status.json')
            now = time.monotonic()
            captured_at = frame_status.get('captured_at', bridge.get('color_received_at', 0))
            age = now - captured_at
            bridge_fresh = 0 <= now - bridge.get('updated_at', 0) <= 1.0
            running = self._alive('bridge') and (self._external or self._alive('camera'))
            error = self._error
            for name, process in self._processes.items():
                if process.poll() is not None:
                    error = '%s exited (%s). Check ROS log below.' % (name, process.returncode)
            if not error and self._external and bridge_fresh and not bridge.get('streams', {}).get('color', {}).get('publishers', 0):
                error = 'External camera mode: no RGB publisher found in ROS domain %s. Stop views and ROS2, uncheck existing publisher, then start the local camera.' % os.getenv('R1_CAMERA_ROS_DOMAIN_ID', '42')
            return {
                'configured': self.configuration_error() is None,
                'active': any(self._alive(name) for name in self._processes),
                'running': running, 'connected': running and bridge_fresh and 0 <= age <= 0.5,
                'external_camera': self._external,
                'camera_fps': self._fps,
                'camera_profile': self._profile,
                'depth_enabled': bool(bridge_fresh and bridge.get('streams', {}).get('aligned_depth', {}).get('publishers', 0)) if self._external else CAMERA_PROFILES[self._profile][1],
                'gesture_running': self._alive('gesture'),
                'gesture_configured': Path(self.gesture_python).is_file() and Path(self.gesture_model).is_file(),
                'domain_id': os.getenv('R1_CAMERA_ROS_DOMAIN_ID', '42'),
                'topics': dict(TOPICS), 'streams': bridge.get('streams', {}) if bridge_fresh else {},
                'color_age_seconds': round(age, 3) if running and captured_at > 0 else None,
                'users': sorted(self._users), 'can_stop': not self._users,
                'conflicting_controllers': bridge.get('conflicting_controllers', []) if bridge_fresh else [],
                'error': error or self.configuration_error() or bridge.get('error'),
                'output': list(self._logs),
            }

    def _launch(self, name, command, env):
        guarded = [self.python, '-m', 'backend.infrastructure.process.guard', str(os.getpid()), *command]
        # Linux ties the parent-death signal to the thread that spawns the
        # child. Keep that thread alive when an HTTP worker is retired.
        process = self._launcher.submit(
            subprocess.Popen, guarded, env=env, cwd=str(PROJECT_ROOT),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            start_new_session=True, text=True,
        ).result()
        self._processes[name] = process

        def output():
            for line in process.stdout:
                self._logs.append('%s: %s' % (name, line.rstrip()[:1000]))
            process.stdout.close()
        threading.Thread(target=output, name='ros2-' + name + '-log', daemon=True).start()

    def _driver_command(self, fps, depth, env):
        # env comes from ros_environment(), whose hooks set ROS_DISTRO for the detected prefix.
        prefix = Path(os.getenv('R1_ROS_PREFIX', '/opt/ros/' + env.get('ROS_DISTRO', 'jazzy')))
        launch_file = prefix / 'share/realsense2_camera/launch/rs_launch.py'
        launch_text = launch_file.read_text() if launch_file.is_file() else ''
        legacy = 'rgb_camera.profile' in launch_text and 'rgb_camera.color_profile' not in launch_text
        # Foxy 4.51 / SDK 2.51 can exhaust its synthetic-frame pool when
        # aligned depth, both infrared streams and pointcloud run together.
        # Navigation needs native RGB + aligned metric depth, not these extras.
        extras = 'false' if legacy else depth
        command = [self.python, '-c', 'from ros2cli.cli import main; raise SystemExit(main())',
                   'launch', 'realsense2_camera', 'rs_launch.py', 'camera_name:=camera',
                   'enable_color:=true', 'enable_depth:=' + depth,
                   'enable_infra1:=' + extras, 'enable_infra2:=' + extras,
                   'enable_sync:=' + depth, 'align_depth.enable:=' + depth,
                   'pointcloud.enable:=' + extras]
        if legacy:
            # On Orin Nano the legacy alignment pipeline fell behind at VGA.
            # Keep RGB-only at VGA, and reduce both streams when alignment runs.
            color_size = '424x240' if depth == 'true' else '640x480'
            command += ['rgb_camera.profile:=%sx%d' % (color_size, fps),
                        'depth_module.profile:=480x270x%d' % fps,
                        'initial_reset:=true']
        else:
            command += ['camera_namespace:=/', 'publish_tf:=true',
                        'rgb_camera.color_profile:=640x480x%d' % fps,
                        'depth_module.depth_profile:=640x480x%d' % fps,
                        'depth_module.infra_profile:=640x480x%d' % fps]
        # Disable exposure-priority FPS reductions without disabling exposure
        # control. Node name/namespace differences are handled by /**.
        config = Path(self._directory.name) / 'camera.yaml'
        config.write_text('/**:\n  ros__parameters:\n    rgb_camera.auto_exposure_priority: false\n    rgb_camera.power_line_frequency: 1\n')
        # Foxy 4.51 evaluates this launch argument as a Python expression.
        command.append('config_file:=' + (repr(str(config)) if legacy else str(config)))
        if os.getenv('R1_D415_SERIAL'):
            command.append('serial_no:=_' + os.environ['R1_D415_SERIAL'])
        return command

    def start(self, *, external=False, profile='rgb_depth'):
        with self._lock:
            if profile not in CAMERA_PROFILES:
                raise Ros2CameraError('Unknown camera profile.')
            fps, has_depth = CAMERA_PROFILES[profile]
            depth = 'true' if has_depth else 'false'
            if self._alive('bridge'):
                if not (self._external or self._alive('camera')):
                    raise Ros2CameraError('Camera driver exited. Stop ROS2 and restart after inspecting logs.')
                return self.status()
            if self._users:
                raise Ros2CameraError('Stop camera consumers before restarting ROS2.')
            try:
                self._stop_processes()
                env = ros_environment()
                if self._directory is not None:
                    self._directory.cleanup()
                ipc_root = os.getenv('R1_ROS_IPC_DIR')
                if ipc_root is None and os.path.isdir('/dev/shm') and os.access('/dev/shm', os.W_OK):
                    ipc_root = '/dev/shm'
                self._directory = tempfile.TemporaryDirectory(prefix='r1-ros2-', dir=ipc_root)
                self._external = external
                self._fps = fps
                self._profile = profile
                self._error = None
                self._logs.clear()
                if not external:
                    self._launch('camera', self._driver_command(fps, depth, env), env)
                self._launch('bridge', [self.python, '-m', 'backend.shared.camera.ros2_worker', 'bridge',
                                        self._directory.name, '--bridge-hz', str(max(20, fps))], env)
            except Exception as exc:
                self._error = str(exc)
                self._stop_processes()
                raise Ros2CameraError(str(exc)) from exc
            return self.status()

    def start_gesture(self):
        with self._lock:
            if not self.status()['running']:
                raise Ros2CameraError('Start the ROS2 camera node first.')
            if self._alive('gesture'):
                return self.status()
            if not Path(self.gesture_python).is_file() or not Path(self.gesture_model).is_file():
                raise Ros2CameraError('MediaPipe Python/model missing. Set R1_GESTURE_PYTHON and R1_GESTURE_MODEL (see backend/ROS2.md).')
            for filename in ('gesture.json', 'gesture.jpg'):
                try:
                    (Path(self._directory.name) / filename).unlink()
                except FileNotFoundError:
                    pass
            try:
                self._launch('gesture', [self.gesture_python, '-m', 'backend.shared.camera.ros2_worker',
                                         'gesture', self.gesture_model, self._directory.name], ros_environment())
            except Exception as exc:
                raise Ros2CameraError(str(exc)) from exc
            return self.status()

    def stop_gesture(self):
        with self._lock:
            if 'gesture_motion' in self._users:
                raise Ros2CameraError('Stop gesture control before stopping recognition.')
            self._terminate('gesture')
            return self.status()

    def acquire(self, name):
        with self._lock:
            if not self._alive('bridge') or not (self._external or self._alive('camera')):
                raise Ros2CameraError('Start the ROS2 camera node using the ROS2 camera panel first.')
            self._users.add(name)

    def release(self, name):
        with self._lock:
            self._users.discard(name)

    def gesture(self):
        with self._lock:
            if not self._alive('bridge') or not self._alive('gesture'):
                return {}
            return self._read_json('gesture.json')

    def frame_path(self):
        with self._lock:
            if not self._alive('bridge') or self._directory is None:
                raise Ros2CameraError('ROS2 camera bridge is not running.')
            return Path(self._directory.name) / 'frame.npz'

    def gesture_stream(self):
        last_modified = None
        while True:
            with self._lock:
                if not self._alive('gesture') or self._directory is None:
                    return
                path = Path(self._directory.name) / 'gesture.jpg'
            try:
                modified = path.stat().st_mtime_ns
                if modified != last_modified:
                    jpeg = path.read_bytes()
                    last_modified = modified
                    yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n'
            except FileNotFoundError:
                pass
            time.sleep(0.05)

    def _terminate(self, name):
        process = self._processes.pop(name, None)
        if process is None:
            return
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=3)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)

    def _stop_processes(self):
        for name in ('gesture', 'bridge', 'camera'):
            self._terminate(name)

    def stop(self):
        with self._lock:
            if self._users:
                raise Ros2CameraError('Stop camera consumers first: ' + ', '.join(sorted(self._users)))
            self._stop_processes()
            if self._directory is not None:
                self._directory.cleanup()
                self._directory = None
            self._error = None
            return self.status()

    def shutdown(self):
        with self._lock:
            self._users.clear()
            try:
                self.stop()
            finally:
                self._launcher.shutdown()


class Ros2Capture:
    """Adapter for the shared vision worker; never opens USB or creates DDS readers."""
    def __init__(self, service):
        self.service = service
        self.sequence = None
        self._examined_frame = None
        self._projection = None
        self.last_source_wall_at = None
        self.started = False

    def start(self, *, need_depth=False):
        self.service.acquire('vision')
        self.started = True

    def read(self, *, need_depth=True):
        import numpy as np
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            try:
                with self.service.frame_path().open('rb') as frame:
                    stat = os.fstat(frame.fileno())
                    identity = (stat.st_dev, stat.st_ino, stat.st_mtime_ns, need_depth)
                    if identity == self._examined_frame:
                        time.sleep(0.01)
                        continue
                    with np.load(frame, allow_pickle=False) as data:
                        sequence = int(data['sequence'])
                        captured = float(data['captured_at'])
                        depth_captured = float(data['depth_captured_at'])
                        self._examined_frame = identity
                        now = time.monotonic()
                        if (sequence == self.sequence or not 0 <= now - captured <= 0.4
                                or (need_depth and not 0 <= now - depth_captured <= 0.4)):
                            time.sleep(0.01)
                            continue
                        image = data['color']
                        depth = data['depth'] if need_depth else None
                        intrinsics = data['k'] if need_depth else None
                self.sequence = sequence
                self.last_source_wall_at = time.time() - (time.monotonic() - min(captured, depth_captured) if need_depth else time.monotonic() - captured)
                if not need_depth:
                    return image, None, None
                if depth.shape != image.shape[:2] or intrinsics.shape != (3, 3):
                    raise Ros2CameraError('Aligned ROS depth/color dimensions or CameraInfo are invalid.')
                fx, fy = float(intrinsics[0, 0]), float(intrinsics[1, 1])
                if not np.isfinite(intrinsics).all() or fx <= 0 or fy <= 0:
                    raise Ros2CameraError('ROS depth CameraInfo has invalid intrinsics.')
                key = (depth.shape, fx, fy, float(intrinsics[0, 2]), float(intrinsics[1, 2]))
                if self._projection is None or self._projection[0] != key:
                    height, width = depth.shape
                    x = (np.arange(width, dtype=np.float32) - key[3]) / fx
                    y = ((np.arange(height, dtype=np.float32) - key[4]) / fy)[:, None]
                    self._projection = (key, x, y)
                _, x, y = self._projection
                valid = np.isfinite(depth) & (depth > 0)
                depth[~valid] = 0
                points = np.empty(depth.shape + (3,), dtype=depth.dtype)
                np.multiply(depth, x, out=points[..., 0])
                np.multiply(depth, y, out=points[..., 1])
                points[..., 2] = depth
                return image, valid.astype(np.float32), points
            except FileNotFoundError:
                time.sleep(0.01)
        raise TimeoutError('Waiting for fresh ROS2 RGB' + (' + synchronized aligned depth/CameraInfo.' if need_depth else '.'))

    def stop(self):
        if self.started:
            self.service.release('vision')
            self.started = False

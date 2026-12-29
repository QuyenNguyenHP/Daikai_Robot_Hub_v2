"""Backend side of the D415 obstacle worker: mount file, freshness and gate input.

No ROS and no locks: it is read inside the 20 Hz command loop.
"""
import json
import math
import os
import time
from pathlib import Path

from backend.core.paths import PROJECT_ROOT
from backend.features.lidar_slam import lidar_gate
from backend.features.robot_navigation import depth_obstacles

MAX_AGE_S = 0.6
# The worker already dropped depth noise, so two 5 cm cells are an obstacle.
MIN_CELLS = 2
NO_FLOOR = 'D415 sees no free floor ahead'


class DepthMonitor:
    def __init__(self, read_json, path, alive, request):
        self._read_json = read_json
        self._path = path
        self._alive = alive
        self._request = request
        self.mount_file = Path(os.getenv('R1_D415_MOUNT', str(PROJECT_ROOT / 'data/d415_mount.json')))

    def mount(self):
        try:
            return depth_obstacles.validate_mount(json.loads(self.mount_file.read_text()))
        except (OSError, ValueError):
            return None

    def prepare(self, settings):
        """Files the worker expects; call before it starts."""
        for name in ('depth_requests', 'depth_acks'):
            self._path(name).mkdir(parents=True, exist_ok=True)
        for name in ('depth.json', 'color.jpg'):
            try:
                self._path(name).unlink()
            except FileNotFoundError:
                pass
        self._path('depth_mount.json').write_text(json.dumps(self.mount()))
        self.write_lane(settings)

    def write_lane(self, settings):
        """The front corridor of the gate, drawn by the worker in its pictures."""
        path = self._path('depth_lane.json')
        tmp = path.with_name('.depth_lane.json.tmp')
        tmp.write_text(json.dumps({
            'half_width': settings['footprint_half_width_m'],
            'edge': settings['footprint_half_width_m'] + settings['margin_m'],
            'front': settings['footprint_front_m'], 'stop': settings['footprint_front_m'] + settings['depth_front_stop_m']}))
        os.replace(str(tmp), str(path))

    def _apply(self, mount):
        self.mount_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.mount_file.with_name('.%s.tmp' % self.mount_file.name)
        tmp.write_text(json.dumps(mount, indent=1))
        os.replace(str(tmp), str(self.mount_file))
        self._path('depth_mount.json').write_text(json.dumps(mount))
        self._request('mount')

    def calibrate(self):
        """Measure camera height and tilt from the floor; keeps the forward offset."""
        result = self._request('calibrate')
        mount = dict(result['mount'], forward=(self.mount() or {}).get('forward', 0.0))
        if depth_obstacles.validate_mount(mount) is None:
            raise ValueError('The calibration result is not plausible.')
        self._apply(mount)
        return dict(depth_obstacles.describe(mount), floor_share=result.get('floor_share'))

    def set_forward(self, forward):
        mount = self.mount()
        if mount is None:
            raise ValueError('Calibrate the floor first.')
        mount = depth_obstacles.validate_mount(dict(mount, forward=float(forward)))
        if mount is None:
            raise ValueError('The forward offset must be between -0.5 and 0.5 m.')
        self._apply(mount)
        return depth_obstacles.describe(mount)

    def picture(self):
        """The newest picture as bytes, or None. Read whole through one open file: the worker
        replaces the file 15 times a second, so its size and content must not be read apart."""
        path = self._path('color.jpg')
        try:
            return path.read_bytes() if path is not None else None
        except FileNotFoundError:
            return None

    def state(self, settings):
        """{'ready', 'reason', 'directions', 'blind', ...} from the newest frame."""
        frame = self._read_json('depth.json')
        captured = frame.get('captured_at')
        age = time.monotonic() - captured if isinstance(captured, (int, float)) and captured > 0 else None
        points = frame.get('points')
        reason = None
        if not self._alive('depth'):
            reason = 'D415 obstacle worker is not running'
        elif frame.get('error'):
            reason = 'D415: %s' % frame['error']
        elif age is None or not math.isfinite(age) or not 0 <= age <= MAX_AGE_S:
            reason = 'D415 depth is stale'
        elif not frame.get('calibrated'):
            reason = 'D415 floor is not calibrated'
        elif not frame.get('pose_ok') or not isinstance(points, list):
            reason = 'D415 has no robot odometry'
        directions = None
        if reason is None:
            directions = lidar_gate.evaluate(points, lidar_gate.for_depth(settings, MIN_CELLS))
        visible_from = (frame.get('view') or {}).get('floor_visible_from_m')
        return {'ready': reason is None, 'reason': reason, 'age_s': None if age is None else round(age, 3),
                'obstacle': directions and lidar_gate.obstacle_text(directions, visible_from),
                # Missing information counts as no floor.
                'floor_clear': (frame.get('floor_ahead') or {}).get('clear') is True,
                'floor_share': (frame.get('floor_ahead') or {}).get('share'),
                'blind': bool(frame.get('blind')), 'directions': directions}

    def status(self, settings, include_points=False):
        frame = self._read_json('depth.json')
        mount = self.mount()
        result = dict(self.state(settings), running=self._alive('depth'), calibrated=mount is not None,
                      mount=frame.get('view') or (depth_obstacles.describe(mount) if mount else None),
                      hz=frame.get('hz'), valid_ratio=frame.get('valid_ratio'), floor=frame.get('floor'))
        if include_points:
            result['points'] = frame.get('points') or [] if result['ready'] else []
        return result

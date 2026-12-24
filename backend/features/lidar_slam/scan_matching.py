"""Global localization: find the robot pose on a saved map from one lidar scan.

numpy only, no ROS. The backend runs it as a separate process
(`python -m backend.features.lidar_slam.scan_matching MAP_YAML SCAN_JSON`) so the CPU work stays out
of the Unitree backend process. It prints one JSON object.

Method: a distance field (metres to the nearest occupied cell, capped) is built
from the map. Every free position on a 0.2 m grid and every heading in 5° steps
is scored by the mean distance of the scan points to walls; the best poses are
refined to 0.05 m / 1°. A result is accepted only when it fits well and no
clearly different pose fits almost as well (symmetric rooms are refused).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

CAP_M = 0.5               # distance field cap
COARSE_STEP_M = 0.2
COARSE_YAW_DEG = 5
MIN_POINTS = 60
MAX_RANGE_M = 10.0
ACCEPT_MEAN_M = 0.10      # mean distance of scan points to walls (real maps carry ray noise)
ACCEPT_INLIERS = 0.7      # share of points within INLIER_M of a wall
INLIER_M = 0.1
AMBIGUITY_MARGIN_M = 0.02 # a distinct pose must be at least this much worse ...
AMBIGUITY_RATIO = 1.5     # ... and at least this many times worse
DISTINCT_M = 0.6
DISTINCT_DEG = 25


class MatchError(RuntimeError):
    pass


def load_map(yaml_path):
    """Occupancy (True = wall) with row 0 at the top, resolution and origin."""
    from PIL import Image
    text = Path(yaml_path).read_text()
    meta = {}
    for line in text.splitlines():
        if ':' in line:
            key, value = line.split(':', 1)
            meta[key.strip()] = value.strip()
    origin = [float(v) for v in meta['origin'].strip('[]').split(',')]
    if abs(origin[2]) > 1e-6:
        raise MatchError('Maps with a rotated origin are not supported.')
    image = Path(meta['image'])
    if not image.is_absolute():
        image = Path(yaml_path).parent / image
    pixels = np.asarray(Image.open(str(image)).convert('L'))
    negate = meta.get('negate', '0') not in ('0', 'false')
    occupancy = (255.0 - pixels) / 255.0
    if negate:
        occupancy = 1.0 - occupancy
    occupied = occupancy > float(meta.get('occupied_thresh', 0.65))
    free = occupancy < float(meta.get('free_thresh', 0.196))
    return occupied, free, float(meta['resolution']), origin[0], origin[1]


def distance_field(occupied, resolution, cap=CAP_M):
    """Euclidean distance (m) to the nearest occupied cell, capped at `cap`."""
    radius = int(math.ceil(cap / resolution))
    height, width = occupied.shape
    field = np.full(occupied.shape, cap, dtype=np.float32)
    padded = np.zeros((height + 2 * radius, width + 2 * radius), dtype=bool)
    padded[radius:radius + height, radius:radius + width] = occupied
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            d = math.hypot(dx, dy) * resolution
            if d >= cap:
                continue
            shifted = padded[radius + dy:radius + dy + height, radius + dx:radius + dx + width]
            np.minimum(field, np.where(shifted, d, cap), out=field)
    return field


class Matcher:
    def __init__(self, occupied, free, resolution, origin_x, origin_y):
        self.res = resolution
        self.ox, self.oy = origin_x, origin_y
        self.height, self.width = occupied.shape
        self.field = distance_field(occupied, resolution)
        # Candidate robot positions: free cells away from walls, on a coarse grid.
        step = max(1, int(round(COARSE_STEP_M / resolution)))
        mask = free & (self.field >= 0.15)
        rows, cols = np.nonzero(mask[::step, ::step])
        rows, cols = rows * step, cols * step
        self.candidates = np.stack((self.ox + cols * resolution,
                                    self.oy + (self.height - 1 - rows) * resolution), axis=1)

    def scores(self, positions, yaws, points):
        """Mean capped distance and inlier share for every (position, yaw)."""
        c, s = np.cos(yaws), np.sin(yaws)
        # rotated[k, n] for yaw k and point n
        rx = c[:, None] * points[None, :, 0] - s[:, None] * points[None, :, 1]
        ry = s[:, None] * points[None, :, 0] + c[:, None] * points[None, :, 1]
        wx = positions[:, 0, None, None] + rx[None]
        wy = positions[:, 1, None, None] + ry[None]
        col = np.floor((wx - self.ox) / self.res).astype(np.int64)
        row = self.height - 1 - np.floor((wy - self.oy) / self.res).astype(np.int64)
        inside = (col >= 0) & (col < self.width) & (row >= 0) & (row < self.height)
        d = np.full(col.shape, CAP_M, dtype=np.float32)
        d[inside] = self.field[row[inside], col[inside]]
        return d.mean(axis=2), (d < INLIER_M).mean(axis=2)

    def refine(self, x, y, yaw):
        offsets = np.arange(-0.25, 0.2501, 0.05)
        grid = np.array([(x + dx, y + dy) for dx in offsets for dy in offsets])
        yaws = yaw + np.radians(np.arange(-6, 7, 1))
        return grid, yaws

    def match(self, points):
        if len(points) < MIN_POINTS:
            raise MatchError('Too few scan points (%d) to localize.' % len(points))
        if not len(self.candidates):
            raise MatchError('The map has no free area to search.')
        yaws = np.radians(np.arange(0, 360, COARSE_YAW_DEG))
        coarse = []
        for start in range(0, len(self.candidates), 32):
            chunk = self.candidates[start:start + 32]
            mean, _ = self.scores(chunk, yaws, points)
            for i, k in zip(*np.unravel_index(np.argsort(mean, axis=None)[:8], mean.shape)):
                coarse.append((float(mean[i, k]), float(chunk[i, 0]), float(chunk[i, 1]), float(yaws[k])))
        coarse.sort()
        # Refine the best few distinct hypotheses.
        hypotheses = []
        for score, x, y, yaw in coarse:
            if all(not self.same(x, y, yaw, h) for h in hypotheses):
                hypotheses.append((x, y, yaw))
            if len(hypotheses) == 4:
                break
        refined = []
        for x, y, yaw in hypotheses:
            grid, yaw_set = self.refine(x, y, yaw)
            mean, inliers = self.scores(grid, yaw_set, points)
            i, k = np.unravel_index(np.argmin(mean), mean.shape)
            refined.append({'x': float(grid[i, 0]), 'y': float(grid[i, 1]),
                            'yaw': math.atan2(math.sin(yaw_set[k]), math.cos(yaw_set[k])),
                            'mean_m': float(mean[i, k]), 'inliers': float(inliers[i, k])})
        refined.sort(key=lambda r: r['mean_m'])
        best = refined[0]
        rival = next((r for r in refined[1:] if not self.same(best['x'], best['y'], best['yaw'],
                                                             (r['x'], r['y'], r['yaw']))), None)
        result = dict(best, points=len(points),
                      rival_mean_m=None if rival is None else rival['mean_m'],
                      rival=None if rival is None else [rival['x'], rival['y'], rival['yaw']])
        if best['mean_m'] > ACCEPT_MEAN_M or best['inliers'] < ACCEPT_INLIERS:
            result['ok'] = False
            result['reason'] = ('Scan does not fit the map well enough (mean %.2f m, %d%% of points on walls). '
                                'Check that this is the right map, or set the pose by hand.'
                                % (best['mean_m'], round(best['inliers'] * 100)))
        elif rival is not None and (rival['mean_m'] - best['mean_m'] < AMBIGUITY_MARGIN_M
                                    or rival['mean_m'] < AMBIGUITY_RATIO * best['mean_m']):
            result['ok'] = False
            result['reason'] = ('Two different poses fit almost equally well (the room looks symmetric). '
                                'Set the pose by hand, or turn the robot so more distinctive walls are visible.')
        else:
            result['ok'] = True
        return result

    @staticmethod
    def same(x, y, yaw, other):
        ox, oy, oyaw = other
        dyaw = abs(math.degrees(math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw))))
        return math.hypot(x - ox, y - oy) < DISTINCT_M and dyaw < DISTINCT_DEG


def scan_points(scan):
    points = np.asarray(scan.get('points') or [], dtype=np.float64).reshape(-1, 2)
    return points[np.hypot(points[:, 0], points[:, 1]) <= MAX_RANGE_M]


def main():
    try:
        occupied, free, resolution, ox, oy = load_map(sys.argv[1])
        scan = json.loads(Path(sys.argv[2]).read_text())
        result = Matcher(occupied, free, resolution, ox, oy).match(scan_points(scan))
    except (MatchError, OSError, ValueError, KeyError) as exc:
        result = {'ok': False, 'reason': str(exc)}
    print(json.dumps(result))


if __name__ == '__main__':
    main()

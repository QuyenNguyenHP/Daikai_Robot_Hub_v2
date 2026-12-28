"""Obstacles seen by the head D415, for Nav2 and the Hub gate. No ROS imports.

Frames: camera optical (x right, y down, z forward) and base_link on the floor
under the robot (x forward, y left, z up). The mount is the floor plane in the
camera frame, measured by calibrate(): `normal` points up and `height` is the
camera height, so the height of a camera point p is normal . p + height.

The camera sits on the head: a low obstacle leaves the picture before the robot
reaches it. ObstacleMemory therefore keeps obstacle cells, and frees a cell only
when the camera sees the floor there again, or after MEMORY_S (NEAR_MEMORY_S close to the
robot). Frames taken in a fast turn do not change the memory: a small error in
time or heading would smear every obstacle.
"""
import math

import numpy as np

MIN_DEPTH = 0.3            # D415 limit; closer pixels are invalid
MAX_DEPTH = 4.5
MAX_RANGE = 3.0            # ground distance used for obstacles
# A point counts as an obstacle above this height. The floor looks up to a few
# centimetres high while the robot sways, more so far away.
MIN_HEIGHT = 0.10
HEIGHT_PER_METRE = 0.015
MAX_HEIGHT = 1.50          # above the robot's head it passes underneath
FLOOR_BAND = 0.05
CELL_M = 0.05
CELL_KEY = 1 << 24         # more cells than a map is wide
CELL_POINTS = 4            # fewer points in a cell are treated as depth noise
FLOOR_POINTS = 4
MEMORY_S = 15.0
NEAR_MEMORY_S = 30.0       # within NEAR_M, where a low obstacle is below the picture
NEAR_M = 1.0
MAX_MEMORY_TURN = 0.5      # rad/s
MIN_VALID_RATIO = 0.10     # below this the camera is covered or against a wall
MAX_TILT_CORRECTION = math.radians(6)
MAX_HEIGHT_CORRECTION = 0.08
# Driving ahead needs floor in this share of the cells of the front corridor.
MIN_FLOOR_SHARE = 0.7
FLOOR_EDGE_M = 0.05        # the edge of the picture moves while the robot sways
FLOOR_BAND_M = 0.20        # shortest stretch that is checked
SCAN_BINS = 720
FIRST_BIN = -math.pi


class CalibrationError(ValueError):
    pass


def camera_points(depth, k, step=2):
    """(points N x 3, valid ratio) from a metric depth image, every `step` pixels."""
    depth = depth[::step, ::step]
    rows, columns = np.nonzero(np.isfinite(depth) & (depth >= MIN_DEPTH) & (depth <= MAX_DEPTH))
    z = depth[rows, columns].astype(np.float64)
    x = (columns * step - k[0][2]) / k[0][0] * z
    y = (rows * step - k[1][2]) / k[1][1] * z
    # Far surfaces beyond MAX_DEPTH still count as "seen".
    seen = int(np.count_nonzero(np.isfinite(depth) & (depth >= MIN_DEPTH)))
    return np.stack((x, y, z), axis=1), seen / float(max(1, depth.size))


def validate_mount(mount):
    """Mount as plain floats, or None when missing or implausible."""
    try:
        normal = np.asarray([float(v) for v in mount['normal']])
        height, forward = float(mount['height']), float(mount.get('forward', 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    if normal.shape != (3,) or not np.isfinite(normal).all() or abs(np.linalg.norm(normal) - 1) > 0.01:
        return None
    if not 0.4 <= height <= 2.2 or not -0.5 <= forward <= 0.5:
        return None
    return {'normal': normal.tolist(), 'height': height, 'forward': forward}


def describe(mount, k=None, rows=None):
    """Angles for display; with intrinsics also where the lowest pixel meets the floor."""
    nx, ny, nz = mount['normal']
    pitch = math.asin(max(-1.0, min(1.0, -nz)))
    result = {'height_m': round(mount['height'], 3), 'forward_m': round(mount['forward'], 3),
              'pitch_deg': round(math.degrees(pitch), 1),
              'roll_deg': round(math.degrees(math.atan2(nx, -ny)), 1)}
    if k is not None and rows:
        below = pitch + math.atan2(rows - 1 - k[1][2], k[1][1])
        result['floor_visible_from_m'] = (round(mount['height'] / math.tan(below) + mount['forward'], 2)
                                          if 0.01 < below < math.pi / 2 else None)
    return result


def calibrate(points, seed=0):
    """Floor plane from points taken while the robot stands still on a clear floor."""
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 500:
        raise CalibrationError('Too few depth points. Check that the D415 is running and sees the floor.')
    rng = np.random.default_rng(seed)
    sample = points[rng.choice(len(points), min(len(points), 6000), replace=False)]
    best, best_count = None, 0
    for _ in range(400):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[1] > 0:                   # image y points down, so up is -y
            normal = -normal
        # The floor is seen from above with little roll; walls are not.
        if not _plausible(normal, -float(normal @ a)):
            continue
        count = int(np.count_nonzero(np.abs(sample @ normal - normal @ a) < 0.03))
        if count > best_count:
            best, best_count = (normal, -float(normal @ a)), count
    if best is None:
        raise CalibrationError('No floor found. Tilt the camera down until the floor in front of the robot is visible.')
    normal, height = best
    for limit in (0.03, 0.02):
        near = points[np.abs(points @ normal + height) < limit]
        centre = near.mean(axis=0)
        normal_new = np.linalg.svd(near - centre, full_matrices=False)[2][2]
        normal = -normal_new if normal_new[1] > 0 else normal_new
        height = -float(normal @ centre)
    heights = points @ normal + height
    share = float(np.mean(np.abs(heights) < 0.03))
    if not _plausible(normal, height) or share < 0.15:
        raise CalibrationError('The floor is not clear enough: only %d%% of the picture is floor.' % round(share * 100))
    if float(np.mean(heights < -0.08)) > 0.03:
        raise CalibrationError('The plane found has points below it (a table or step?). Clear the floor in front of the robot.')
    return {'normal': [float(v) for v in normal], 'height': height, 'forward': 0.0}, share


def _plausible(normal, height):
    return (0.4 <= height <= 2.2 and abs(math.atan2(normal[0], -normal[1])) < math.radians(15)
            and math.radians(-10) < math.asin(max(-1.0, min(1.0, -normal[2]))) < math.radians(80))


def corrected(points, mount):
    """(normal, height, floor found): the mount adjusted to the floor in this frame.

    The robot leans while walking. Only points already close to the calibrated
    floor take part and the correction is small, so an obstacle cannot become
    the floor; without enough floor the calibration is used unchanged.
    """
    normal0, height0 = np.asarray(mount['normal']), mount['height']
    normal, height = normal0, height0
    for band in (0.12, 0.06):
        distance = np.linalg.norm(points, axis=1)
        near = points[np.abs(points @ normal + height) < band * np.maximum(1.0, distance / 2.0)]
        if len(near) < 300:
            return normal0, height0, False
        near = near[::max(1, len(near) // 3000)]
        centre = near.mean(axis=0)
        values, vectors = np.linalg.eigh((near - centre).T @ (near - centre) / len(near))
        # A narrow strip of floor does not define a tilt.
        if values[1] < 0.05 ** 2 or values[0] > 0.04 ** 2:
            return normal0, height0, False
        normal = vectors[:, 0] if vectors[:, 0] @ normal0 > 0 else -vectors[:, 0]
        height = -float(normal @ centre)
        angle = math.acos(max(-1.0, min(1.0, float(normal @ normal0))))
        if angle > MAX_TILT_CORRECTION or abs(height - height0) > MAX_HEIGHT_CORRECTION:
            return normal0, height0, False
    return normal, height, True


def to_base(points, normal, height, forward):
    """Camera points to base_link; the camera is assumed to face straight ahead."""
    ahead = np.array([0.0, 0.0, 1.0]) - normal[2] * np.asarray(normal)
    ahead /= np.linalg.norm(ahead)
    left = np.cross(normal, ahead)
    return np.stack((points @ ahead + forward, points @ left, points @ normal + height), axis=1)


def classify(base, box=(0.23, 0.23, 0.33)):
    """(obstacle xy, floor xy) of base_link points; points on the robot itself are dropped."""
    front, rear, half = box
    x, y, z = base.T
    distance = np.hypot(x, y)
    own = (x <= front) & (x >= -rear) & (np.abs(y) <= half)
    use = ~own & (distance <= MAX_RANGE)
    obstacle = use & (z > MIN_HEIGHT + HEIGHT_PER_METRE * distance) & (z < MAX_HEIGHT)
    floor = use & (np.abs(z) < FLOOR_BAND + HEIGHT_PER_METRE * distance)
    return obstacle, floor


def lane_marks(base, obstacle, floor, lane):
    """Masks for the pictures: in the front corridor of the gate or beside it.

    Only `ahead` can stop the robot, `edge` slows it down; Nav2 plans around `beside`.
    """
    x, y = base[:, 0], base[:, 1]
    inside = (x > lane['front']) & (np.abs(y) <= lane['half_width'])
    edge = (x > lane['front']) & (np.abs(y) <= lane['edge']) & ~inside
    return {'ahead': obstacle & inside, 'edge': obstacle & edge, 'beside': obstacle & ~inside & ~edge, 'free': floor & inside,
            'stop': inside & floor & (np.abs(x - lane['stop']) < 0.015)}


def floor_share(floor_xy, nearest, lane):
    """Share of the front corridor where the camera sees floor, 0 to 1.

    Checked from the nearest visible floor (`nearest`, None without any) to the
    stop line, at least over FLOOR_BAND_M.
    """
    if nearest is None:
        return 0.0
    start = max(lane['front'], nearest) + FLOOR_EDGE_M
    rows = int(math.ceil(max(lane['stop'] - start, FLOOR_BAND_M) / CELL_M - 1e-6))
    columns = max(1, int(round(2 * lane['half_width'] / CELL_M)))
    xy = np.asarray(floor_xy, dtype=float).reshape(-1, 2)
    row = np.floor((xy[:, 0] - start) / CELL_M).astype(int)
    column = np.floor((xy[:, 1] + lane['half_width']) / CELL_M).astype(int)
    inside = (row >= 0) & (row < rows) & (column >= 0) & (column < columns)
    count = np.bincount(row[inside] * columns + column[inside], minlength=rows * columns)
    return float(np.mean(count >= FLOOR_POINTS))


def cells(xy, minimum):
    """Integer grid cells holding at least `minimum` points."""
    if not len(xy):
        return np.empty((0, 2), dtype=np.int64)
    index = np.floor(xy / CELL_M).astype(np.int64)
    # One number per cell: np.unique(axis=0) takes several times longer.
    found, count = np.unique(index[:, 0] * CELL_KEY + index[:, 1] + CELL_KEY // 2, return_counts=True)
    found = found[count >= minimum]
    return np.stack((found // CELL_KEY, found % CELL_KEY - CELL_KEY // 2), axis=1)


def transform(xy, pose):
    """Points from the frame at `pose` (x, y, yaw) to its parent frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    return np.stack((pose[0] + c * xy[:, 0] - s * xy[:, 1], pose[1] + s * xy[:, 0] + c * xy[:, 1]), axis=1)


def inverse(xy, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = np.asarray(xy, dtype=np.float64).reshape(-1, 2) - np.asarray(pose[:2])
    return np.stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]), axis=1)


class ObstacleMemory:
    """Obstacle cells in the odom frame."""

    def __init__(self):
        self.seen = {}
        self.last = None           # (time, yaw) of the last frame

    def update(self, obstacle_xy, floor_xy, pose, now):
        """Add one frame (base_link points) taken at time `now` and robot `pose` in odom."""
        last, self.last = self.last, (now, pose[2])
        for cell, at in list(self.seen.items()):
            near = math.hypot((cell[0] + 0.5) * CELL_M - pose[0], (cell[1] + 0.5) * CELL_M - pose[1]) < NEAR_M
            if now - at > (NEAR_MEMORY_S if near else MEMORY_S):
                del self.seen[cell]
        if last is not None:
            turn = abs(math.atan2(math.sin(pose[2] - last[1]), math.cos(pose[2] - last[1])))
            if turn > MAX_MEMORY_TURN * (now - last[0]):
                return
        marked = {tuple(c) for c in cells(transform(obstacle_xy, pose), CELL_POINTS).tolist()}
        for cell in cells(transform(floor_xy, pose), FLOOR_POINTS).tolist():
            if tuple(cell) not in marked:
                self.seen.pop(tuple(cell), None)
        for cell in marked:
            self.seen[cell] = now

    def points(self, pose, reach=MAX_RANGE + 0.5):
        """Remembered cell centres in base_link at robot `pose`, within `reach`."""
        if not self.seen:
            return np.empty((0, 2))
        xy = inverse((np.asarray(list(self.seen), dtype=np.float64) + 0.5) * CELL_M, pose)
        return xy[np.hypot(xy[:, 0], xy[:, 1]) <= reach]

    def clear(self):
        self.seen.clear()


def virtual_scan(xy):
    """Nearest obstacle for each of SCAN_BINS bearings around base_link, inf when free.

    The memory decides what is free, so a bearing without a remembered obstacle
    may clear the costmap.
    """
    ranges = np.full(SCAN_BINS, np.inf)
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    distance = np.hypot(xy[:, 0], xy[:, 1])
    width = 2 * math.pi / SCAN_BINS
    for (x, y), d in zip(xy, distance):
        if d < 0.05:
            continue
        half = math.asin(min(1.0, CELL_M / 2 / d))
        centre = math.atan2(y, x) - FIRST_BIN
        first, last = int(round((centre - half) / width)), int(round((centre + half) / width))
        index = np.arange(first, last + 1) % SCAN_BINS
        ranges[index] = np.minimum(ranges[index], d)
    return ranges

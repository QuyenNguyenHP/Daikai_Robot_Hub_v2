"""Turn points clicked on the map into a path the robot can follow, or refuse it.

Pure logic, no ROS. The path runs from the robot through every point in
straight lines. Corners are rounded where there is room. The result is refused
when it leaves the known free area, passes too close to a wall or keep-out zone,
or comes back near itself: Nav2's controller follows the path pose closest to
the robot, so on such a path it could jump ahead.
"""
import math

import numpy as np

from backend.features.lidar_slam.map_files import FREE, OCCUPIED, UNKNOWN

MAX_POINTS = 50
MAX_LENGTH_M = 100.0
MIN_LENGTH_M = 0.5
SPACING_M = 0.05
MERGE_M = 0.1            # points closer than this to the previous one are dropped
START_MERGE_M = 0.3      # a first point this close to the robot adds no useful leg
CLEARANCE_MARGIN_M = 0.05
START_RELAX_M = 0.6      # the robot may start close to a wall, but not get closer
CORNER_CUT_M = 0.8
# The controller looks 0.6 m ahead and turns in place when that point is more than
# 45 degrees to the side, which happens on arcs tighter than about this radius.
SHARP_RADIUS_M = 0.5
SHARP_ANGLE = math.radians(45)
SELF_GAP_M = 1.5         # path length between two poses before they count as "coming back"
SELF_DISTANCE_M = 0.5


class PathError(ValueError):
    """The path is refused; `at` is the map position of the problem, if any."""

    def __init__(self, message, at=None):
        super().__init__(message)
        self.at = None if at is None else [round(float(at[0]), 2), round(float(at[1]), 2)]


def body_clearance(settings):
    """Distance from the path to a wall that lets the body turn on the spot."""
    return math.hypot(max(float(settings['footprint_front_m']), float(settings['footprint_rear_m'])),
                      float(settings['footprint_half_width_m'])) + CLEARANCE_MARGIN_M


class Clearance:
    """Map lookups around points: cell value and distance to the nearest wall."""

    def __init__(self, pixels, resolution, origin_x, origin_y, radius):
        self.resolution = resolution
        self.origin = (origin_x, origin_y)
        self.height, self.width = pixels.shape
        self.pad = int(math.ceil(radius / resolution)) + 1
        self.pixels = np.pad(pixels, self.pad, mode='constant', constant_values=UNKNOWN)
        rows, columns = np.mgrid[-self.pad:self.pad + 1, -self.pad:self.pad + 1]
        # Half a cell is taken off: the wall may start at the near edge of its cell.
        self.distances = np.maximum(np.hypot(rows, columns).ravel() * resolution - resolution / 2, 0.0)
        self.rows, self.columns = rows.ravel(), columns.ravel()

    def look(self, points):
        """(cell values, distance to the nearest wall or inf) for an N x 2 array."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        column = np.floor((points[:, 0] - self.origin[0]) / self.resolution).astype(int)
        row = self.height - 1 - np.floor((points[:, 1] - self.origin[1]) / self.resolution).astype(int)
        inside = (column >= 0) & (column < self.width) & (row >= 0) & (row < self.height)
        column = np.where(inside, column, 0) + self.pad
        row = np.where(inside, row, 0) + self.pad
        values = np.where(inside, self.pixels[row, column], UNKNOWN)
        near = self.pixels[row[:, None] + self.rows, column[:, None] + self.columns] == OCCUPIED
        walls = np.where(near, self.distances, np.inf).min(axis=1)
        return values, np.where(inside, walls, np.inf)


def _line(a, b):
    count = max(1, int(math.ceil(math.dist(a, b) / SPACING_M)))
    return [(a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count) for i in range(1, count + 1)]


def _corner(before, corner, after, cut):
    """(tangent start, arc points, radius) of a corner rounded `cut` metres before it."""
    a1 = math.atan2(corner[1] - before[1], corner[0] - before[0])
    a2 = math.atan2(after[1] - corner[1], after[0] - corner[0])
    turn = math.atan2(math.sin(a2 - a1), math.cos(a2 - a1))
    start = (corner[0] - cut * math.cos(a1), corner[1] - cut * math.sin(a1))
    if abs(turn) < 1e-3:
        return corner, [], math.inf, turn
    radius = cut / math.tan(abs(turn) / 2)
    side = 1.0 if turn > 0 else -1.0
    cx, cy = start[0] - side * radius * math.sin(a1), start[1] + side * radius * math.cos(a1)
    count = max(2, int(math.ceil(radius * abs(turn) / SPACING_M)))
    arc = []
    for i in range(1, count + 1):
        angle = a1 + turn * i / count
        arc.append((cx + side * radius * math.sin(angle), cy - side * radius * math.cos(angle)))
    return start, arc, radius, turn


def build(start, points, yaw, pixels, resolution, origin_x, origin_y, clearance):
    """Path from `start` through `points`, ending at heading `yaw` (None: as it arrives).

    Returns {'poses': [[x, y, yaw]], 'length_m', 'sharp_corners': [[x, y, degrees]]}.
    `pixels` must already contain the recorded low obstacles and keep-out zones as walls.
    """
    if not points or len(points) > MAX_POINTS:
        raise PathError('A path needs 1 to %d points.' % MAX_POINTS)
    nodes = [(float(start[0]), float(start[1]))]
    for index, point in enumerate(points):
        node = (float(point[0]), float(point[1]))
        if not all(math.isfinite(v) for v in node):
            raise PathError('Path points must be finite numbers.')
        limit = START_MERGE_M if index == 0 and len(points) > 1 else MERGE_M
        if math.dist(nodes[-1], node) >= limit:
            nodes.append(node)
    length = sum(math.dist(a, b) for a, b in zip(nodes, nodes[1:]))
    if length < MIN_LENGTH_M:
        raise PathError('The path is shorter than %.1f m.' % MIN_LENGTH_M)
    if length > MAX_LENGTH_M:
        raise PathError('The path is longer than %.0f m.' % MAX_LENGTH_M)

    field = Clearance(pixels, resolution, origin_x, origin_y, clearance)

    def clear(samples):
        values, walls = field.look(samples)
        return bool((values == FREE).all() and (walls >= clearance).all())

    line = [nodes[0]]
    sharp = []
    for before, corner, after in zip(nodes, nodes[1:], nodes[2:]):
        room = min(CORNER_CUT_M, math.dist(before, corner) / 2, math.dist(corner, after) / 2)
        for cut in (room, room / 2):
            entry, arc, radius, turn = _corner(before, corner, after, cut)
            if radius >= SPACING_M and clear(arc or [corner]):
                break
        else:
            entry, arc, radius = corner, [], 0.0      # no room: keep the corner
        if radius < SHARP_RADIUS_M and abs(turn) > SHARP_ANGLE:
            sharp.append([round(corner[0], 2), round(corner[1], 2), round(math.degrees(turn))])
        line += _line(line[-1], entry) + arc
    line += _line(line[-1], nodes[-1])
    samples = np.asarray(line)
    steps = np.hypot(*np.diff(samples, axis=0).T)
    keep = np.concatenate([[True], steps > 1e-6])
    samples = samples[keep]
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(samples, axis=0).T))])

    values, walls = field.look(samples)
    if values[0] == OCCUPIED:
        raise PathError('The robot pose is inside a wall, recorded obstacle or keep-out zone; localize first.', samples[0])
    needed = np.full(len(samples), clearance)
    needed[along <= START_RELAX_M] = min(clearance, max(0.0, walls[0] - resolution))
    for bad, message in (
            (values == OCCUPIED, 'The path crosses a wall, recorded obstacle or keep-out zone.'),
            # Unmapped specks right where the robot already stands are not an obstacle.
            ((values != FREE) & (along > MERGE_M), 'The path crosses an area that was not mapped.'),
            (walls < needed, 'The path passes closer than %.2f m to a wall, recorded obstacle or keep-out zone.' % clearance)):
        if bad.any():
            raise PathError(message, samples[int(np.argmax(bad))])

    coarse, distance = samples[::2], along[::2]
    close = ((np.hypot(coarse[:, None, 0] - coarse[None, :, 0], coarse[:, None, 1] - coarse[None, :, 1]) < SELF_DISTANCE_M)
             & (distance[None, :] - distance[:, None] > SELF_GAP_M))
    if close.any():
        raise PathError('The path crosses or comes back within %.1f m of itself.' % SELF_DISTANCE_M,
                        coarse[int(np.argmax(close.any(axis=0)))])

    headings = np.arctan2(*np.diff(samples, axis=0).T[::-1])
    headings = np.append(headings, headings[-1] if yaw is None else float(yaw))
    return {'poses': [[round(float(x), 3), round(float(y), 3), round(float(h), 4)]
                      for (x, y), h in zip(samples, headings)],
            'length_m': round(float(along[-1]), 2), 'sharp_corners': sharp}

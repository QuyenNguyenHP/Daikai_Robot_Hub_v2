"""Low obstacles recorded by the D415 while the lidar maps a room. No ROS imports.

The lidar sees only at head height, so tables, chairs and boxes are missing in
its map. MapRecorder collects them in the map frame. They are saved as a layer of
their own, NAME.low.pgm (same size as the map, 0 = obstacle, 254 = nothing):

* the planner map and the check of drawn paths treat them as walls;
* amcl and Auto localize never read them, because the lidar cannot see them.
"""
import math
import os
from pathlib import Path

import numpy as np

from backend.features.robot_navigation.depth_obstacles import (
    CELL_M, CELL_POINTS, FLOOR_POINTS, MAX_MEMORY_TURN, cells, transform)

RECORD_RANGE = 2.5         # farther depth is too coarse for a map
# One frame with an obstacle in a cell counts +1, one with floor there -1. A
# person walking past stays in a cell for less than MIN_SPAN_S; one who
# stood there is removed when the camera sees the floor again.
MIN_SCORE = 12             # 15 frames a second
MAX_SCORE = 38
MIN_SPAN_S = 1.5
# The lidar already has the walls. D415 cells beside them would only make
# walls thicker and doorways narrower.
NEAR_WALL_M = 0.20         # as KNOWN_WALL_M of the detour check
OBSTACLE, EMPTY = 0, 254


class MapRecorder:
    """Obstacle evidence per 5 cm cell of the map frame."""

    def __init__(self):
        self.found = {}            # cell -> [score, first seen, last seen]
        self.last = None           # (time, yaw) of the last frame
        self.changed = False

    def update(self, obstacle_xy, floor_xy, pose, now):
        """Add one frame (base_link points) taken at time `now` and robot `pose` on the map."""
        last, self.last = self.last, (now, pose[2])
        if last is None:
            return
        turn = abs(math.atan2(math.sin(pose[2] - last[1]), math.cos(pose[2] - last[1])))
        if turn > MAX_MEMORY_TURN * (now - last[0]):
            return

        def near(xy):
            xy = np.asarray(xy, dtype=float).reshape(-1, 2)
            return transform(xy[np.hypot(xy[:, 0], xy[:, 1]) <= RECORD_RANGE], pose)

        marked = {tuple(c) for c in cells(near(obstacle_xy), CELL_POINTS).tolist()}
        for cell in cells(near(floor_xy), FLOOR_POINTS).tolist():
            cell = tuple(cell)
            entry = None if cell in marked else self.found.get(cell)
            if entry is not None:
                entry[0] -= 1
                if entry[0] <= 0:
                    del self.found[cell]
                self.changed = True
        for cell in marked:
            entry = self.found.setdefault(cell, [0, now, now])
            entry[0] = min(MAX_SCORE, entry[0] + 1)
            entry[2] = now
            self.changed = True

    def points(self):
        """Centres (map frame) of the cells seen often enough."""
        kept = [cell for cell, (score, first, last) in self.found.items()
                if score >= MIN_SCORE and last - first >= MIN_SPAN_S]
        return (np.asarray(sorted(kept), dtype=float).reshape(-1, 2) + 0.5) * CELL_M

    def clear(self):
        self.found.clear()
        self.last = None
        self.changed = True


def _grow(mask, radius):
    """`mask` grown by `radius` cells."""
    height, width = mask.shape
    padded = np.pad(mask, radius, mode='constant')
    result = np.zeros_like(mask)
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dy * dy + dx * dx <= radius * radius:
                result |= padded[radius + dy:radius + dy + height, radius + dx:radius + dx + width]
    return result


def layer(points, pixels, resolution, origin_x, origin_y):
    """Boolean layer (row 0 at the top) for a saved map, without cells at its walls."""
    height, width = pixels.shape
    mask = np.zeros((height, width), dtype=bool)
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    column = np.floor((points[:, 0] - origin_x) / resolution).astype(int)
    row = height - 1 - np.floor((points[:, 1] - origin_y) / resolution).astype(int)
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    mask[row[inside], column[inside]] = True
    return mask & ~_grow(pixels == 0, int(round(NEAR_WALL_M / resolution)))


def layer_points(mask, resolution, origin_x, origin_y):
    """Cell centres of a layer in the map frame."""
    row, column = np.nonzero(mask)
    return np.stack((origin_x + (column + 0.5) * resolution,
                     origin_y + (mask.shape[0] - row - 0.5) * resolution), axis=1)


def write_layer(path, mask):
    path = Path(path)
    image = np.where(mask, OBSTACLE, EMPTY).astype(np.uint8)
    tmp = path.with_name('.%s.tmp' % path.name)
    tmp.write_bytes(b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes())
    os.replace(str(tmp), str(path))


def read_layer(path, shape):
    """Boolean layer, empty when the map has none; ValueError when it does not fit the map."""
    from PIL import Image
    path = Path(path)
    if not path.is_file():
        return np.zeros(shape, dtype=bool)
    with Image.open(str(path)) as handle:
        mask = np.asarray(handle.convert('L')) < 128
    if mask.shape != tuple(shape):
        raise ValueError('its size differs from the map')
    return mask

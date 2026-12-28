"""Leave a drawn path around an unexpected obstacle and join it again. No ROS imports."""
import math

import numpy as np

LOOK_AHEAD_M = 2.5
# The gate stops the robot for anything within 0.40 m of its centre line, so the
# drawn path needs a little more. Nav2's own detour may pass closer; it is
# replaced only when the body would no longer fit.
CLEARANCE_M = 0.45
DETOUR_CLEARANCE_M = 0.33
BEYOND_M = 0.5             # keep off the path this far past the last blocked pose
KNOWN_WALL_M = 0.2


def unexpected(points, occupied, resolution, origin):
    """Points (map frame) that are not a wall of the saved map.

    `occupied` is a boolean grid, row 0 at the lowest y (OccupancyGrid order).
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(points):
        return points
    pad = int(math.ceil(KNOWN_WALL_M / resolution))
    rows, columns = np.mgrid[-pad:pad + 1, -pad:pad + 1]
    near = np.hypot(rows, columns) * resolution <= KNOWN_WALL_M
    rows, columns = rows[near], columns[near]
    column = np.floor((points[:, 0] - origin[0]) / resolution).astype(int)[:, None] + columns
    row = np.floor((points[:, 1] - origin[1]) / resolution).astype(int)[:, None] + rows
    inside = (row >= 0) & (row < occupied.shape[0]) & (column >= 0) & (column < occupied.shape[1])
    wall = occupied[np.where(inside, row, 0), np.where(inside, column, 0)] & inside
    return points[~wall.any(axis=1)]


def check(poses, planned, robot, obstacles):
    """What to do about obstacles on the path ahead of the robot.

    `planned` marks poses that already belong to a detour. Returns None when the
    way is clear, 'end' when the obstacle covers the end of the path, or
    the index of the pose at which a detour should join the path again.
    """
    obstacles = np.asarray(obstacles, dtype=float).reshape(-1, 2)
    if not len(obstacles) or len(poses) < 2:
        return None
    xy = np.asarray([pose[:2] for pose in poses], dtype=float)
    start = int(np.argmin(np.hypot(*(xy - np.asarray(robot[:2])).T)))
    ahead = xy[start:]
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(ahead, axis=0).T))])
    distance = np.hypot(ahead[:, None, 0] - obstacles[None, :, 0],
                        ahead[:, None, 1] - obstacles[None, :, 1]).min(axis=1)
    limit = np.where(np.asarray(planned[start:], dtype=bool), DETOUR_CLEARANCE_M, CLEARANCE_M)
    blocked = distance < limit
    if not (blocked & (along <= LOOK_AHEAD_M)).any():
        return None
    first = int(np.argmax(blocked))
    last = first
    # Gaps shorter than BEYOND_M belong to the same obstacle.
    for index in range(first, len(ahead)):
        if distance[index] < CLEARANCE_M:
            last = index
        elif along[index] - along[last] >= BEYOND_M:
            return start + index
    return 'end'


def splice(poses, planned, rejoin, detour):
    """(poses, planned) with `detour` ([x, y] from the robot) in front of poses[rejoin:]."""
    points = []
    for x, y in detour:
        if not points or math.dist(points[-1], (x, y)) > 0.02:
            points.append((float(x), float(y)))
    if len(points) < 2:
        raise ValueError('The planner returned no detour.')
    end = poses[rejoin]
    if math.dist(points[-1], end[:2]) > 0.5:
        raise ValueError('The detour does not reach the path.')
    head = []
    following = points[1:] + [tuple(end[:2])]
    for (x, y), (nx, ny) in zip(points, following):
        yaw = math.atan2(ny - y, nx - x) if math.dist((x, y), (nx, ny)) > 1e-3 else end[2]
        head.append([round(x, 3), round(y, 3), round(yaw, 4)])
    return head + list(poses[rejoin:]), [True] * len(head) + list(planned[rejoin:])

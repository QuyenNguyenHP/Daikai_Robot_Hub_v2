"""Lidar clearance gate for autonomous velocity commands.

Pure Python, no ROS imports: shared by the backend and unit tests.
Scan points are in the robot base frame (x forward, y left, metres). Each
travel direction has a corridor: the robot footprint plus a side margin,
extending `stop` metres beyond the footprint edge. A direction is blocked when
at least `min_points` points fall inside its corridor, so a single bad return
cannot stop the robot, and an obstacle a few centimetres wide still can.
The front stop is short for the lidar (front_stop_m) and longer for the D415
(depth_front_stop_m), which loses sight of low obstacles close to the robot. With
a point in the front corridor within SLOW_FRONT_M the robot drives at SLOW_SPEED,
because it coasts for about 0.7 s after a stop. In front only the width of the body
stops it: a point in the side margin just slows it down, so that it passes a gap
that is a little wider than the body.
Points inside the footprint (the robot's own head, arms or body) are ignored.
"""
import math

import numpy as np

DEFAULT_SETTINGS = {
    'enabled': True,
    'front_stop_m': 0.2,
    'depth_front_stop_m': 0.5,
    'rear_stop_m': 0.4,
    'side_stop_m': 0.3,
    'margin_m': 0.05,
    'footprint_front_m': 0.20,
    'footprint_rear_m': 0.20,
    'footprint_half_width_m': 0.30,
    'min_points': 3,
    'max_age_s': 0.35,
}

LIMITS = {
    'front_stop_m': (0.2, 3.0),
    'depth_front_stop_m': (0.3, 3.0),
    'rear_stop_m': (0.1, 3.0),
    'side_stop_m': (0.1, 2.0),
    'margin_m': (0.0, 0.5),
    'footprint_front_m': (0.05, 1.0),
    'footprint_rear_m': (0.05, 1.0),
    'footprint_half_width_m': (0.05, 1.0),
    'min_points': (1, 50),
    'max_age_s': (0.15, 1.0),
}

SLOW_FRONT_M = 0.5
SLOW_SPEED = 0.2           # m/s; the R1 does not step below about 0.1 m/s
GAP_TURN = math.radians(25)

DIRECTIONS = ('front', 'rear', 'left', 'right')


def validate_settings(values, current=None):
    """Return merged settings; raise ValueError for unknown or out-of-range values."""
    merged = dict(DEFAULT_SETTINGS if current is None else current)
    for key, value in values.items():
        if key not in DEFAULT_SETTINGS:
            raise ValueError('Unknown lidar gate setting: %s' % key)
        if key == 'enabled':
            if not isinstance(value, bool):
                raise ValueError('enabled must be true or false.')
            merged[key] = value
            continue
        low, high = LIMITS[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('%s must be a number.' % key)
        if not low <= value <= high:
            raise ValueError('%s must be between %s and %s.' % (key, low, high))
        merged[key] = int(value) if key == 'min_points' else float(value)
    return merged


def for_depth(settings, min_points):
    """The settings with the D415's own front stop and point count."""
    return dict(settings, front_stop_m=settings['depth_front_stop_m'], min_points=min_points)


def evaluate(points, settings):
    """Nearest distance beyond the footprint and blocked flag for each direction."""
    front = settings['footprint_front_m']
    rear = settings['footprint_rear_m']
    half = settings['footprint_half_width_m']
    margin = settings['margin_m']
    corridors = {
        # (axis value beyond the footprint edge, lateral offset, stop distance)
        'front': lambda x, y: (x - front, abs(y) <= half, settings['front_stop_m']),
        'rear': lambda x, y: (-x - rear, abs(y) <= half + margin, settings['rear_stop_m']),
        'left': lambda x, y: (y - half, -rear - margin <= x <= front + margin, settings['side_stop_m']),
        'right': lambda x, y: (-y - half, -rear - margin <= x <= front + margin, settings['side_stop_m']),
    }
    result = {}
    for name, corridor in corridors.items():
        nearest = None
        count = 0
        at = None
        for x, y in points:
            beyond, inside_width, stop = corridor(x, y)
            if not inside_width or beyond <= 0:
                continue
            if nearest is None or beyond < nearest:
                nearest, at = beyond, (x, y)
            if beyond <= stop:
                count += 1
        result[name] = {
            'nearest_m': None if nearest is None else round(nearest, 3),
            'points': count,
            'blocked': count >= settings['min_points'],
        }
        if name == 'front':
            wide = [(x, y) for x, y in points if 0 < x - front <= SLOW_FRONT_M and abs(y) <= half + margin]
            slow = len(wide) >= settings['min_points']
            result[name]['slow'] = slow
            if count < settings['min_points']:
                at = min(wide) if slow else None
            # Position (base_link) of the obstacle that stops or slows the robot.
            result[name]['at'] = None if at is None else [round(float(v), 3) for v in at]
            result[name]['ahead_m'] = None if at is None else round(float(at[0]) - front, 3)
    return result


def obstacle_text(directions, visible_from=None):
    """Where the obstacle in front is, None without one.

    `visible_from`: the camera sees no floor closer than this (base_link x).
    """
    front = directions['front']
    if front['at'] is None:
        return None
    x, y = front['at']
    side = 'in the middle' if abs(y) < 0.1 else '%.2f m %s of the centre' % (abs(y), 'left' if y > 0 else 'right')
    return '%.2f m ahead, %s%s' % (front['ahead_m'], side, ', below the camera view' if visible_from and x < visible_from else '')


def clear_heading(groups, prefer=0.0, limit=math.radians(60)):
    """Smallest turn in place (rad, left positive) after which the front corridor is free.

    `groups` are (points, settings) per sensor. A turn away from the side
    `prefer` (the sign of the plan's bend) counts as 20 degrees longer. The turn
    goes a little into the free range, so a small error does not block it again.
    None when no heading within `limit` is free. Headings with room to spare come
    first, then with the side margin free, then, for a small
    turn into a gap, with only the body width free.
    """
    for margin, beside, ahead, most in ((1, 0.02, 0.05, limit), (1, 0.0, 0.0, limit), (0, 0.0, 0.0, GAP_TURN)):
        found = _clear_heading(groups, prefer, min(limit, most), margin, beside, ahead)
        if found is not None:
            return found
    return None


def _clear_heading(groups, prefer, limit, margin, beside, ahead):
    step = math.radians(2)
    count = int(limit / step)
    angles = np.arange(-count, count + 1) * step
    free = np.ones(len(angles), dtype=bool)
    for points, settings in groups:
        half = settings['footprint_half_width_m'] + margin * settings['margin_m'] + beside
        front = settings['footprint_front_m']
        stop = front + settings['front_stop_m'] + ahead
        xy = np.asarray(points, dtype=float).reshape(-1, 2)
        cos, sin = np.cos(angles)[:, None], np.sin(angles)[:, None]
        x = cos * xy[:, 0] + sin * xy[:, 1]
        y = -sin * xy[:, 0] + cos * xy[:, 1]
        free &= ((x > front) & (x <= stop) & (np.abs(y) <= half)).sum(axis=1) < settings['min_points']
    if not free.any():
        return None
    cost = np.abs(angles) + np.where(angles * prefer < 0, math.radians(20), 0.0)
    best = int(np.argmin(np.where(free, cost, np.inf)))
    if best == count:
        return 0.0
    side = 1 if angles[best] > 0 else -1
    room = 0
    while room < 8 and 0 <= best + side * (room + 1) < len(angles) and free[best + side * (room + 1)]:
        room += 1
    return float(angles[best] + side * (room // 2) * step)


def apply(desired, directions):
    """Zero velocity components heading into a blocked corridor and slow down near a
    front obstacle; turning stays allowed."""
    vx, vy, omega = desired
    reasons = []
    if vx > 0 and directions['front']['blocked']:
        vx = 0.0
        reasons.append('front')
    elif vx > SLOW_SPEED and directions['front']['slow']:
        vx = SLOW_SPEED
        reasons.append('slow: obstacle within %.1f m' % SLOW_FRONT_M)
    elif vx < 0 and directions['rear']['blocked']:
        vx = 0.0
        reasons.append('rear')
    if vy > 0 and directions['left']['blocked']:
        vy = 0.0
        reasons.append('left')
    elif vy < 0 and directions['right']['blocked']:
        vy = 0.0
        reasons.append('right')
    return (vx, vy, omega), reasons

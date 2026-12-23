"""Lidar clearance gate for autonomous velocity commands.

Pure Python, no ROS imports: shared by the backend and unit tests.
Scan points are in the robot base frame (x forward, y left, metres). Each
travel direction has a corridor: the robot footprint plus a side margin,
extending `stop` metres beyond the footprint edge. A direction is blocked when
at least `min_points` points fall inside its corridor, so a single bad return
cannot stop the robot, and an obstacle a few centimetres wide still can.
Points inside the footprint (the robot's own head, arms or body) are ignored.
"""
import math

DEFAULT_SETTINGS = {
    'enabled': True,
    'front_stop_m': 0.6,
    'rear_stop_m': 0.4,
    'side_stop_m': 0.3,
    'margin_m': 0.10,
    'footprint_front_m': 0.20,
    'footprint_rear_m': 0.20,
    'footprint_half_width_m': 0.30,
    'min_points': 3,
    'max_age_s': 0.35,
}

LIMITS = {
    'front_stop_m': (0.2, 3.0),
    'rear_stop_m': (0.1, 3.0),
    'side_stop_m': (0.1, 2.0),
    'margin_m': (0.0, 0.5),
    'footprint_front_m': (0.05, 1.0),
    'footprint_rear_m': (0.05, 1.0),
    'footprint_half_width_m': (0.05, 1.0),
    'min_points': (1, 50),
    'max_age_s': (0.15, 1.0),
}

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


def evaluate(points, settings):
    """Nearest distance beyond the footprint and blocked flag for each direction."""
    front = settings['footprint_front_m']
    rear = settings['footprint_rear_m']
    half = settings['footprint_half_width_m']
    margin = settings['margin_m']
    corridors = {
        # (axis value beyond the footprint edge, lateral offset, stop distance)
        'front': lambda x, y: (x - front, abs(y) <= half + margin, settings['front_stop_m']),
        'rear': lambda x, y: (-x - rear, abs(y) <= half + margin, settings['rear_stop_m']),
        'left': lambda x, y: (y - half, -rear - margin <= x <= front + margin, settings['side_stop_m']),
        'right': lambda x, y: (-y - half, -rear - margin <= x <= front + margin, settings['side_stop_m']),
    }
    result = {}
    for name, corridor in corridors.items():
        nearest = None
        count = 0
        for x, y in points:
            beyond, inside_width, stop = corridor(x, y)
            if not inside_width or beyond <= 0:
                continue
            if nearest is None or beyond < nearest:
                nearest = beyond
            if beyond <= stop:
                count += 1
        result[name] = {
            'nearest_m': None if nearest is None else round(nearest, 3),
            'points': count,
            'blocked': count >= settings['min_points'],
        }
    return result


def apply(desired, directions):
    """Zero velocity components heading into a blocked corridor; turning stays allowed."""
    vx, vy, omega = desired
    reasons = []
    if vx > 0 and directions['front']['blocked']:
        vx = 0.0
        reasons.append('front')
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

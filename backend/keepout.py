"""Keep-out zones: axis-aligned rectangles in the map frame the robot must not enter.

Pure logic, no ROS. Used three ways:

* baked into a second map (``compose``) that Nav2's planner costmap reads, so
  planned paths go around the zones; amcl keeps the clean map, because the
  lidar cannot see a zone;
* by the Hub's autonomous gate (``apply``), which zeroes the linear part of an
  Auto Walk, Hand Control or Navigation command that would move the robot's
  footprint into a zone (turning stays allowed, and moving out is allowed);
* to refuse navigation goals inside a zone (``footprint_violation``).
"""
import math

MAX_ZONES = 50
LIMIT_M = 500.0
MIN_SIZE_M = 0.05
# The command is projected this far ahead; a short step is lengthened so a slow
# command still sees the zone before the body reaches it.
HORIZON_S = 1.0
MIN_STEP_M = 0.3
MARGIN_M = 0.10


class KeepoutError(ValueError):
    pass


def normalize_zones(values):
    """Validated list of {x0, y0, x1, y1} with x0 < x1 and y0 < y1."""
    if not isinstance(values, (list, tuple)):
        raise KeepoutError('Zones must be a list.')
    if len(values) > MAX_ZONES:
        raise KeepoutError('At most %d keep-out zones per map.' % MAX_ZONES)
    zones = []
    for value in values:
        try:
            x0, y0, x1, y1 = (float(value[key]) for key in ('x0', 'y0', 'x1', 'y1'))
        except (KeyError, TypeError, ValueError):
            raise KeepoutError('Each zone needs numeric x0, y0, x1, y1.')
        if not all(math.isfinite(v) and abs(v) <= LIMIT_M for v in (x0, y0, x1, y1)):
            raise KeepoutError('Zone corners must be finite and within %g m.' % LIMIT_M)
        x0, x1 = sorted((x0, x1))
        y0, y1 = sorted((y0, y1))
        if x1 - x0 < MIN_SIZE_M or y1 - y0 < MIN_SIZE_M:
            raise KeepoutError('Zones must be at least %g m on each side.' % MIN_SIZE_M)
        zones.append({'x0': round(x0, 3), 'y0': round(y0, 3), 'x1': round(x1, 3), 'y1': round(y1, 3)})
    return zones


def body_points(settings):
    """Footprint outline and centre in base_link, from the gate settings."""
    f = float(settings['footprint_front_m'])
    b = float(settings['footprint_rear_m'])
    w = float(settings['footprint_half_width_m'])
    return [(0.0, 0.0), (f, w), (f, -w), (-b, w), (-b, -w), (f, 0.0), (-b, 0.0), (0.0, w), (0.0, -w)]


def depth(x, y, zone, margin=0.0):
    """How far (m) a point lies inside a zone grown by `margin`; 0 outside."""
    inside = min(x - (zone['x0'] - margin), (zone['x1'] + margin) - x,
                 y - (zone['y0'] - margin), (zone['y1'] + margin) - y)
    return inside if inside > 0 else 0.0


def footprint_violation(x, y, yaw, zones, points, margin=0.0):
    """Sum of the depths of the footprint points inside any zone."""
    c, s = math.cos(yaw), math.sin(yaw)
    total = 0.0
    for px, py in points:
        wx, wy = x + c * px - s * py, y + s * px + c * py
        for zone in zones:
            total += depth(wx, wy, zone, margin)
    return total


def apply(desired, pose, zones, settings):
    """(velocity, reasons): drop vx/vy that would push the footprint into a zone."""
    vx, vy, wz = desired
    if not zones or (vx == 0 and vy == 0):
        return desired, []
    x, y, yaw = float(pose['x']), float(pose['y']), float(pose['yaw'])
    points = body_points(settings)
    dx, dy = vx * HORIZON_S, vy * HORIZON_S
    step = math.hypot(dx, dy)
    if step < MIN_STEP_M:
        dx, dy = dx * MIN_STEP_M / step, dy * MIN_STEP_M / step
    c, s = math.cos(yaw), math.sin(yaw)
    nx, ny = x + c * dx - s * dy, y + s * dx + c * dy
    now = footprint_violation(x, y, yaw, zones, points, MARGIN_M)
    ahead = footprint_violation(nx, ny, yaw, zones, points, MARGIN_M)
    # Moving out of (or along the edge of) a zone is allowed; moving deeper is not.
    if ahead > now + 1e-6:
        return (0.0, 0.0, wz), ['keep-out zone']
    return desired, []


def planner_grow(settings):
    """How far zones are grown on the planner map: the planner treats the robot as
    a point with a small inscribed radius, so keep its centre a body half-size
    plus the gate margin away; paths then never trip the Hub's zone check."""
    return max(float(settings['footprint_front_m']), float(settings['footprint_rear_m']),
               float(settings['footprint_half_width_m'])) + MARGIN_M


def compose(pixels, resolution, origin_x, origin_y, zones, grow=0.0):
    """Copy of a map image (row 0 at the top) with every zone, grown by `grow`, painted occupied (0)."""
    image = pixels.copy()
    height, width = image.shape
    for zone in zones:
        zone = {'x0': zone['x0'] - grow, 'y0': zone['y0'] - grow, 'x1': zone['x1'] + grow, 'y1': zone['y1'] + grow}
        c0 = max(0, int(math.floor((zone['x0'] - origin_x) / resolution)))
        c1 = min(width, int(math.ceil((zone['x1'] - origin_x) / resolution)))
        r0 = max(0, height - int(math.ceil((zone['y1'] - origin_y) / resolution)))
        r1 = min(height, height - int(math.floor((zone['y0'] - origin_y) / resolution)))
        if c0 < c1 and r0 < r1:
            image[r0:r1, c0:c1] = 0
    return image

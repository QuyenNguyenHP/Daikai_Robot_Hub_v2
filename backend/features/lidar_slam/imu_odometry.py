"""Laser odometry with the heading of the robot IMU. No ROS imports.

rf2o compares consecutive scans. In a fast in-place turn its heading lags and it
reports a translation that did not happen: in the trace of 2026-12-28 the map
pose moved about 0.6 m while the robot turned on the spot. So the heading comes
from the IMU, and the position is held while the Hub commands no translation.
Without usable IMU samples the step is rf2o's own.

IMU rows are (monotonic time, heading in rad, translation held).
"""
import math

MAX_GAP_S = 0.15           # an IMU row this close to the scan time is needed
MAX_RATE = 4.0             # rad/s; a faster heading change is an IMU reset, not a turn


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_at(rows, at):
    """(heading, held) at monotonic time `at`, or None when the rows do not cover it."""
    before = after = None
    for row in rows:
        if row[0] <= at:
            before = row
        else:
            after = row
            break
    if before is not None and after is not None:
        if after[0] - before[0] > 2 * MAX_GAP_S:
            return None
        part = (at - before[0]) / (after[0] - before[0])
        return before[1] + part * wrap(after[1] - before[1]), bool(before[2] and after[2])
    nearest = before or after
    if nearest is None or abs(at - nearest[0]) > MAX_GAP_S:
        return None
    heading = nearest[1]
    if before is not None and len(rows) > 1:           # newest row is a little older than the scan
        previous = rows[-2]
        if 0 < before[0] - previous[0] <= 2 * MAX_GAP_S:
            heading += wrap(before[1] - previous[1]) * (at - before[0]) / (before[0] - previous[0])
    return heading, bool(nearest[2])


class ImuOdometry:
    def __init__(self):
        self.pose = None           # (x, y, yaw) in odom
        self.velocity = (0.0, 0.0)  # forward m/s, turn rad/s
        self.source = None         # 'imu' or 'lidar'
        self._laser = None
        self._heading = None
        self._at = None

    def update(self, at, laser, rows):
        """Advance to the rf2o pose `laser` (x, y, yaw) of the scan taken at `at`."""
        if not all(math.isfinite(v) for v in laser):
            return self.pose
        heading = heading_at(rows, at)
        if self.pose is None:
            self.pose = tuple(laser)
        else:
            dt = at - self._at
            if dt <= 0:
                return self.pose
            turn = laser_turn = wrap(laser[2] - self._laser[2])
            held = False
            self.source = 'lidar'
            if heading is not None and self._heading is not None:
                measured = wrap(heading[0] - self._heading[0])
                if abs(measured) <= MAX_RATE * dt:
                    turn, self.source = measured, 'imu'
                    held = heading[1] and self._heading[1]
            dx, dy = laser[0] - self._laser[0], laser[1] - self._laser[1]
            middle = self._laser[2] + laser_turn / 2          # rf2o step in the robot frame
            forward = math.cos(middle) * dx + math.sin(middle) * dy
            left = -math.sin(middle) * dx + math.cos(middle) * dy
            if held:
                forward = left = 0.0
            x, y, yaw = self.pose
            middle = yaw + turn / 2
            self.pose = (x + math.cos(middle) * forward - math.sin(middle) * left,
                         y + math.sin(middle) * forward + math.cos(middle) * left, wrap(yaw + turn))
            self.velocity = (forward / dt, turn / dt)
        self._laser, self._heading, self._at = tuple(laser), heading, at
        return self.pose

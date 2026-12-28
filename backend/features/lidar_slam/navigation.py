"""Drive the robot along a move_base plan, through the shared command controller.

move_base only proposes /cmd_vel. This service forwards it to
RobotControlService.stream_velocity while all of these hold:
  * a browser lease is renewed (heartbeat at least every LEASE_SECONDS),
  * the newest cmd_vel is younger than CMD_VEL_MAX_AGE,
  * the goal is still active in move_base.
stream_velocity adds the live FSM check, speed limits and the obstacle gate
(lidar and D415). The D415 camera is reserved while a session runs.
A failure or unknown outcome ends the session with a zero command; nothing is
retried automatically.

Each session keeps a read-only trace (5 Hz): Nav2's command, the command after
the page limits, the gate result, the velocity last sent to the robot (after the
gate and acceleration limit), the Nav2 state, the lidar map pose, the robot IMU
yaw/yaw rate and its tilt (roll, pitch in degrees; roll, pitch rate in rad/s).
Comparing the IMU with the lidar pose shows whether the robot did not move or
the localization did not follow it. Recording never changes the commands.
"""
import math
import secrets
import threading
import time
from collections import deque

from backend.features.lidar_slam.drawn_path import PathError

ZERO = (0.0, 0.0, 0.0)
LEASE_SECONDS = 2.0
CMD_VEL_MAX_AGE = 0.5
MAX_LINEAR = 0.5
MAX_TURN = 1.0
GOAL_TIMEOUT_SECONDS = 600.0
TRACE_PERIOD = 0.2
BEND_TURN = 0.1           # rad/s: below this Nav2 goes straight on
MAX_TOTAL_TURN = 3 * math.pi
PROGRESS_M = 0.3
TURN_HOLD_S = 0.8
# Turn at an obstacle: see TurnControl.
LOOK_S = 0.5
RETRY_S = 8.0
MAX_TRIES = 4
BEND_LIMIT = math.radians(60)
STRAIGHT_LIMIT = math.radians(25)
TURN_COAST_S = 0.2         # the R1 turns on about this long after the command ends
SETTLE_S = 0.7             # until the D415 shows the new view
# Without 0.15 m of driving the goal counts as out of reach: shown after 5 s, stopped after 60 s.
WAIT_PROGRESS_M = 0.15
WAIT_SHOWN_S = 5.0
WAIT_LIMIT_S = 60.0
TRACE_SAMPLES = 3000      # 10 minutes at 5 Hz
FINAL_STATES = {'SUCCEEDED', 'ABORTED', 'REJECTED', 'PREEMPTED', 'RECALLED', 'LOST', 'CANCELLED'}


class NavigationError(RuntimeError):
    pass


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TurnControl:
    """In-place turns of one session: their direction, and an end to turning.

    * At a blocked front corridor the gate would zero vx and leave only the small
      wz of a curve, which the R1 ignores. The robot instead turns once by the
      angle that frees the corridor, measured with the IMU, stops, and looks
      again. Turning until the camera shows a free corridor overshoots by its
      delay: in a narrow passage the robot swung left and right (2026-12-28).
    * With the target almost behind the robot Nav2's sign flickers. A new turn
      keeps its direction for TURN_HOLD_S.
    * The session ends when the robot has turned MAX_TOTAL_TURN without driving
      PROGRESS_M in between.
    """

    def __init__(self, max_turn):
        self.max_turn = max_turn
        self.turned = 0.0            # rad since the last progress
        self.driven = 0.0
        self.direction = 0.0
        self.held = 0.0
        self.blocked = 0.0           # how long the front has been blocked
        self.goal = None             # turn at an obstacle: signed angle still to go
        self.heading = None
        self.running = 0.0
        self.pause = 0.0             # stand still, then look again
        self.tries = 0

    def _count(self, wz, dt):
        self.turned += abs(wz) * dt
        if self.turned > MAX_TOTAL_TURN:
            raise NavigationError('Cannot reach the goal: the robot turned one and a half times without getting '
                                  'ahead. Check the position on the map and the obstacles, then start again.')
        return (0.0, 0.0, wz)

    def _turn_away(self, heading, dt):
        """One step of the turn at an obstacle, None when it is done."""
        self.running += dt
        if heading is None:          # no IMU: assume the robot follows the command
            self.goal -= math.copysign(self.max_turn * dt, self.goal)
            left = abs(self.goal)
        else:
            if self.heading is not None:
                self.goal -= wrap(heading[0] - self.heading)
            self.heading = heading[0]
            left = abs(self.goal) - TURN_COAST_S * abs(heading[1])
        if left <= 0 or self.goal * self.side <= 0 or self.running > self.limit:
            self.goal = None
            self.pause = SETTLE_S
            return None
        return self._count(math.copysign(self.max_turn, self.goal), dt)

    def apply(self, velocity, blocked, no_way, dt, heading=None, clear=None):
        """(velocity, label or None) for one command.

        `heading` is (IMU heading, rate); clear(side, limit) gives the turn that
        frees the front corridor.
        """
        vx, _, wz = velocity
        in_place = abs(vx) < 1e-3
        if no_way and (blocked or in_place):
            self.goal, self.blocked = None, 0.0
            return ZERO, 'Waiting: no way around the obstacle'
        if self.goal is not None:
            step = self._turn_away(heading, dt)
            return step or ZERO, 'Turning away from an obstacle'
        if self.pause > 0:
            self.pause -= dt
            return ZERO, 'Turning away from an obstacle'
        if in_place:
            self.blocked = 0.0
            if abs(wz) < 1e-3:
                return velocity, None
            if wz * self.direction <= 0 and (not self.direction or self.held >= TURN_HOLD_S):
                self.direction, self.held = math.copysign(1.0, wz), 0.0
            self.held += dt
            return self._count(math.copysign(wz, self.direction), dt), None
        self.direction = 0.0
        if not blocked:
            self.blocked = 0.0
            self.driven += vx * dt
            if self.driven >= PROGRESS_M:
                self.turned = self.driven = 0.0
                self.tries = 0
            return velocity, None
        self.blocked += dt
        # Give the planner time to go around first, and somebody walking by time to leave.
        if self.blocked >= (LOOK_S if self.tries < MAX_TRIES else RETRY_S) and clear is not None:
            self.blocked = 0.0
            bends = abs(wz) >= BEND_TURN
            angle = clear(wz if bends else 0.0, BEND_LIMIT if bends else STRAIGHT_LIMIT)
            if angle:
                self.tries += 1
                self.goal, self.side = angle, math.copysign(1.0, angle)
                self.heading = heading[0] if heading else None
                self.running, self.limit = 0.0, abs(angle) / 0.5 + 2.5
                return self._turn_away(heading, dt) or ZERO, 'Turning away from an obstacle'
        return ZERO, 'Waiting: obstacle ahead'


class WaitLimit:
    """Seconds without getting ahead; the session ends after WAIT_LIMIT_S."""

    def __init__(self):
        self.seconds = 0.0
        self.driven = 0.0

    def update(self, sent, dt):
        self.driven += (sent[0] if sent else 0.0) * dt
        self.seconds += dt
        if self.driven >= WAIT_PROGRESS_M:
            self.seconds = self.driven = 0.0
        return self.seconds


def command_from(navigation, *, now_age_limit=CMD_VEL_MAX_AGE, max_linear=MAX_LINEAR, max_turn=MAX_TURN):
    """Bounded (vx, 0, wz) from the newest cmd_vel, or ZERO when stale/invalid."""
    command = navigation.get('cmd_vel') if isinstance(navigation, dict) else None
    if not isinstance(command, dict):
        return ZERO, 'Waiting for move_base velocity'
    try:
        age = float(command['age_s'])
        vx, wz = float(command['vx']), float(command['wz'])
    except (KeyError, TypeError, ValueError):
        return ZERO, 'Invalid move_base velocity'
    if not all(math.isfinite(v) for v in (age, vx, wz)) or not 0 <= age <= now_age_limit:
        return ZERO, 'Stopped: move_base velocity stale'
    # Lateral velocity is not used: the planner is configured non-holonomic.
    vx, wz = clamp(vx, max_linear), clamp(wz, max_turn)
    return (vx, 0.0, wz), 'Following plan'


class RobotNavigationService:
    def __init__(self, lidar, controller, imu=None, camera=None):
        self.lidar = lidar
        self.controller = controller
        self.imu = imu                       # status() of the shared low-state reader, read only
        self.camera = camera                 # shared D415 service: kept running during a session
        self._trace = deque(maxlen=TRACE_SAMPLES)
        self._trace_info = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._stopped_by_user = False
        self._thread = None
        self._waiting = None         # {'reason', 'seconds', 'limit_s'} while the robot gets nowhere
        self._token = None
        self._lease_at = 0.0
        self._state = 'Stopped'
        self._error = None
        self._velocity = ZERO
        self._goal = None
        self._result = None

    def status(self):
        with self._lock:
            running = self._thread is not None and self._thread.is_alive()
            return {'running': running, 'stop_requested': running and self._stop.is_set(),
                    'state': self._state, 'error': self._error, 'waiting': self._waiting, 'velocity': list(self._velocity),
                    'goal': self._goal, 'result': self._result,
                    'lease_remaining_seconds': max(0.0, LEASE_SECONDS - (time.monotonic() - self._lease_at)) if running else 0.0}

    def start_path(self, points, yaw=None, *, max_linear=MAX_LINEAR, max_turn=MAX_TURN):
        """Follow the drawn points; the worker asks Nav2 for a way around unexpected obstacles."""
        if not points:
            raise NavigationError('Draw at least one point.')
        x, y = points[-1]
        return self.start(x, y, 0.0 if yaw is None else yaw, max_linear=max_linear, max_turn=max_turn,
                          send=lambda: self.lidar.send_path(points, yaw))

    def start(self, x, y, yaw, *, max_linear=MAX_LINEAR, max_turn=MAX_TURN, send=None):
        values = (x, y, yaw, max_linear, max_turn)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise NavigationError('Goal and limits must be finite numbers.')
        if not (0 < max_linear <= MAX_LINEAR and 0 < max_turn <= MAX_TURN):
            raise NavigationError('Speed limits must be within %.1f m/s and %.1f rad/s.' % (MAX_LINEAR, MAX_TURN))
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise NavigationError('Navigation is already running.')
            if not self.controller.network_interface:
                raise NavigationError('UNITREE_NETWORK_INTERFACE is not configured.')
        status = self.lidar.status()
        if status['mode'] != 'navigation' or not status['running']:
            raise NavigationError('Start the lidar and navigation on a saved map first.')
        if not status['gate']['fresh']:
            raise NavigationError('Lidar scan is not fresh.')
        if not status['gate']['enabled']:
            raise NavigationError('Enable the lidar safety gate before navigating.')
        depth = status['depth']
        if not depth['ready']:
            raise NavigationError('%s. Navigation needs the D415 for low obstacles.' % depth['reason'])
        pose = status.get('pose') or {}
        if pose.get('age_s') is None or pose['age_s'] > 1.0:
            raise NavigationError('Robot pose on the map is not available yet. Set the initial pose.')
        if self.camera is not None:
            try:
                self.camera.acquire('navigation')
            except Exception as exc:
                raise NavigationError(str(exc)) from exc
        try:
            path = None
            if send is None:
                self.lidar.send_goal(x, y, yaw)
            else:
                path = send()
                x, y, yaw = path['poses'][-1]
        except PathError as exc:             # refused before anything was sent
            self._release_camera()
            raise NavigationError(str(exc)) from exc
        except Exception:
            # Unknown outcome: make sure move_base is not left with a live goal.
            self._release_camera()
            try:
                self.lidar.cancel_goal()
            except Exception:
                pass
            raise
        with self._lock:
            self._token = secrets.token_urlsafe(24)
            self._lease_at = time.monotonic()
            self._state = 'Waiting for a plan'
            self._error = None
            self._result = None
            self._velocity = ZERO
            self._goal = [x, y, yaw]
            self._trace = deque(maxlen=TRACE_SAMPLES)
            self._trace_info = {'goal': [x, y, yaw], 'max_linear': max_linear, 'max_turn': max_turn,
                                'started_at': time.time(), 'start_pose': pose and {k: pose.get(k) for k in ('x', 'y', 'yaw')}}
            if path:
                self._trace_info['path'] = [pose[:2] for pose in path['poses'][::5] + path['poses'][-1:]]
            self._stop.clear()
            self._stopped_by_user = False
            self._thread = threading.Thread(target=self._run, args=(max_linear, max_turn),
                                            name='robot-navigation', daemon=True)
            self._thread.start()
            token = self._token
        return dict(self.status(), lease_token=token)

    def _release_camera(self):
        if self.camera is not None:
            self.camera.release('navigation')

    def heartbeat(self, token):
        with self._lock:
            if not self._token or not secrets.compare_digest(token, self._token) or self._stop.is_set():
                raise NavigationError('Navigation session expired. Start a new goal.')
            if time.monotonic() - self._lease_at > LEASE_SECONDS:
                self._stop.set()
                raise NavigationError('Navigation session expired. Start a new goal.')
            self._lease_at = time.monotonic()
        return self.status()

    def _sample(self, elapsed, navigation, velocity, label):
        """One trace row. Errors here never affect the session."""
        row = {'t': round(elapsed, 2), 'state': navigation.get('state'), 'label': label,
               'command': [round(v, 3) for v in velocity]}
        command = navigation.get('cmd_vel')
        if isinstance(command, dict):
            row['nav2'] = [command.get('vx'), command.get('wz'), command.get('age_s')]
        try:
            gate = self.lidar.last_gate()
            if gate:
                row['gate'] = {'allowed': gate.get('allowed'), 'blocked': gate.get('blocked')}
        except Exception:
            pass
        try:
            pose = self.lidar.map_pose(2.0)
            if pose:
                row['pose'] = [round(pose['x'], 3), round(pose['y'], 3), round(math.degrees(pose['yaw']), 1)]
        except Exception:
            pass
        try:
            # Sampled before this tick is sent, so this is the previous tick.
            row['sent'] = [round(v, 3) for v in self.controller.last_stream_velocity]
        except Exception:
            pass
        if self.imu is not None:
            try:
                imu = self.imu().get('imu') or {}
                rpy, gyro = imu['rpy_deg'], imu['gyroscope_rad_s']
                row['imu'] = [round(rpy[2], 1), round(gyro[2], 3)]
                row['tilt'] = [round(rpy[0], 1), round(rpy[1], 1), round(gyro[0], 3), round(gyro[1], 3)]
            except Exception:
                pass
        with self._lock:
            self._trace.append(row)

    def trace(self):
        with self._lock:
            return dict(self._trace_info, state=self._state, error=self._error, result=self._result,
                        samples=list(self._trace))

    def sent_velocity(self):
        """Velocity last sent by the running session, None without a session."""
        thread = self._thread
        if thread is None or not thread.is_alive():
            return None
        return self.controller.last_stream_velocity

    def _run(self, max_linear, max_turn):
        started = time.monotonic()
        last_sample = [-TRACE_PERIOD]
        turns = TurnControl(max_turn)
        wait = WaitLimit()

        def target(dt):
            with self._lock:
                expired = time.monotonic() - self._lease_at > LEASE_SECONDS
            if expired:
                with self._lock:
                    self._state = 'Stopped: browser connection expired'
                self._stop.set()
                return None
            if time.monotonic() - started > GOAL_TIMEOUT_SECONDS:
                raise NavigationError('Goal timeout reached. Robot stopped.')
            if not self.lidar.navigation_active():
                raise NavigationError('Lidar or navigation stopped.')
            navigation = self.lidar.navigation()
            state = navigation.get('state')
            if state in FINAL_STATES:
                with self._lock:
                    self._result = state
                    self._state = 'Goal reached' if state == 'SUCCEEDED' else 'Stopped: move_base %s %s' % (
                        state.lower(), navigation.get('status_text') or '')
                    if state in ('ABORTED', 'REJECTED'):
                        self._error = 'Cannot reach the goal: %s.' % (
                            navigation.get('status_text') or 'Nav2 found no way (%s)' % state.lower())
                return None
            seconds = wait.update(self.controller.last_stream_velocity, dt)
            obstacle = self.lidar.front_obstacle() if seconds >= WAIT_SHOWN_S else None
            reason = ('%s sees an obstacle %.2f m ahead' % (obstacle['source'], obstacle['distance_m']) if obstacle
                      else 'no free way to it was found')
            if seconds >= WAIT_LIMIT_S:
                raise NavigationError('Cannot reach the goal: %s. Stopped after waiting %d s.' % (reason, WAIT_LIMIT_S))
            velocity, label = command_from(navigation, max_linear=max_linear, max_turn=max_turn)
            if velocity != ZERO:
                velocity, waiting = turns.apply(
                    velocity, velocity[0] > 0 and self.lidar.front_blocked() is True,
                    navigation.get('detour') == 'blocked', dt,
                    self.lidar.imu_heading(), self.lidar.clear_heading)
                label = waiting or label
            with self._lock:
                self._state = label
                self._velocity = velocity
                # A long turn in place is no wait.
                self._waiting = {'reason': reason, 'seconds': int(seconds), 'limit_s': int(WAIT_LIMIT_S)} if (
                    seconds >= WAIT_SHOWN_S and (obstacle or velocity == ZERO)) else None
            elapsed = time.monotonic() - started
            if elapsed - last_sample[0] >= TRACE_PERIOD:
                last_sample[0] = elapsed
                self._sample(elapsed, navigation, velocity, label)
            return velocity

        try:
            self.controller.stream_velocity(target, stop_event=self._stop, recheck_locomotion=True)
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
                self._state = ('Stopped: cannot reach the goal' if str(exc).startswith('Cannot reach')
                               else 'Fault: stopped; start a new goal explicitly')
        finally:
            self._release_camera()
            try:
                state = (self.lidar.navigation() or {}).get('state')
                if state not in FINAL_STATES:
                    self.lidar.cancel_goal()
            except Exception as exc:
                with self._lock:
                    self._error = self._error or 'Could not cancel the move_base goal: %s' % exc
            if self._error is None and (self._result == 'SUCCEEDED' or self._stopped_by_user):
                # Before this thread ends, so no new goal can start in between.
                try:
                    self.lidar.localize_after_stop()
                except Exception as exc:
                    with self._lock:
                        self._error = self._error or 'Could not localize after stopping: %s' % exc
            with self._lock:
                self._velocity = ZERO
                self._waiting = None
                self._token = None
                if self._state in ('Waiting for a plan', 'Following plan', 'Waiting for move_base velocity',
                                   'Turning away from an obstacle', 'Waiting: obstacle ahead',
                                   'Waiting: no way around the obstacle'):
                    self._state = 'Stopped'

    def stop(self):
        self._stopped_by_user = True
        self._stop.set()
        return self.status()

    def shutdown(self):
        self._stopped_by_user = False
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)

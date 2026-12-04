"""Gesture locomotion from ROS perception, through the shared command controller."""
import math
import secrets
import threading
import time


ZERO = (0.0, 0.0, 0.0)
MAX_AGE = 0.4
LEASE_SECONDS = 2.0


class GestureControlError(RuntimeError):
    pass


class GesturePolicy:
    """Remember the accepted gesture while fresh frames confirm a live feed."""
    def __init__(self, linear_speed=0.2, turn_speed=0.4, armed_at=0.0):
        self.linear_speed = linear_speed
        self.turn_speed = turn_speed
        self.armed_at = armed_at
        self.last_source = 0.0
        self.active_gesture = None
        self.active_velocity = ZERO
        self.label = 'Waiting for a fresh hand'

    def reset(self, label):
        self.active_gesture = None
        self.active_velocity = ZERO
        self.label = label
        return ZERO

    def update(self, payload, *, now, wall_now):
        try:
            header = payload['header']['stamp']
            source = float(header['sec']) + float(header['nanosec']) * 1e-9
            received = float(payload['received_at'])
            if (not math.isfinite(source) or not math.isfinite(received)
                    or not 0 <= now - received <= MAX_AGE
                    or not 0 <= wall_now - source <= MAX_AGE
                    or source <= self.armed_at or source < self.last_source):
                return self.reset('Stopped: missing or stale ROS gesture')
            new_frame = source > self.last_source
            self.last_source = source
            hands = payload.get('hands', [])
            status = payload.get('status')
            if status == 'NO_HAND' and hands == []:
                self.label = ('Holding ' + self.active_gesture if self.active_gesture
                              else 'Waiting for a gesture')
                return self.active_velocity
            if status != 'TRACKING':
                return self.reset('Stopped: recognition unavailable')
            if not isinstance(hands, list) or not hands:
                return self.reset('Stopped: no hand')
            labels = []
            for hand in hands:
                score = float(hand.get('score', 0))
                if not math.isfinite(score) or not 0.6 <= score <= 1:
                    return self.reset('Stopped: uncertain gesture')
                labels.append(hand.get('gesture'))
            if 'Closed_Fist' in labels:
                return self.reset('Stopped: closed fist')
            if 'Thumb_Up' in labels:
                return self.reset('Stopped: thumb up')
            if len(set(labels)) != 1:
                return self.reset('Stopped: conflicting hands')
            label = labels[0]
            commands = {'Open_Palm': (self.linear_speed, 0.0, 0.0),
                        'Thumb_Down': (-self.linear_speed, 0.0, 0.0),
                        'Pointing_Down': (-self.linear_speed, 0.0, 0.0),
                        'Pointing_Up': (0.0, 0.0, -self.turn_speed)}
            if label not in commands:
                return self.reset('Stopped: unmapped gesture')
            if not new_frame:
                return self.active_velocity
            self.active_gesture = label
            self.active_velocity = commands[label]
            self.label = 'Holding ' + label
            return self.active_velocity
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
            return self.reset('Stopped: invalid gesture result')


class RobotGestureService:
    def __init__(self, camera, controller):
        self.camera = camera
        self.controller = controller
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._token = None
        self._lease_at = 0.0
        self._dry_run = True
        self._error = None
        self._label = 'Stopped'
        self._velocity = ZERO

    def status(self):
        with self._lock:
            running = self._thread is not None and self._thread.is_alive()
            return {'running': running, 'stop_requested': running and self._stop.is_set(),
                    'dry_run': self._dry_run, 'state': self._label, 'error': self._error,
                    'velocity': self._velocity,
                    'lease_remaining_seconds': max(0.0, LEASE_SECONDS - (time.monotonic() - self._lease_at)) if running else 0.0}

    def start(self, *, dry_run=True, linear_speed=0.2, turn_speed=0.4, required_fsm_id=None):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise GestureControlError('Gesture control is already running.')
            if not (math.isfinite(linear_speed) and 0 < linear_speed <= 0.5
                    and math.isfinite(turn_speed) and 0 < turn_speed <= 0.8):
                raise GestureControlError('Invalid gesture speed limits.')
            if not dry_run and not self.controller.network_interface:
                raise GestureControlError('UNITREE_NETWORK_INTERFACE is not configured.')
            if not self.camera.status()['connected'] or not self.camera.status()['gesture_running']:
                raise GestureControlError('Start ROS2 camera and hand recognition; wait for fresh RGB first.')
            if self.camera.status().get('conflicting_controllers'):
                raise GestureControlError('Stop external ROS2 follow/gesture/arm controllers first.')
            self.camera.acquire('gesture_motion')
            self._token = secrets.token_urlsafe(24)
            self._lease_at = time.monotonic()
            self._dry_run = dry_run
            self._error = None
            self._label = 'Waiting for a fresh gesture'
            self._velocity = ZERO
            self._stop.clear()
            policy = GesturePolicy(linear_speed, turn_speed, armed_at=time.time())
            self._thread = threading.Thread(target=self._run, args=(policy, required_fsm_id), name='ros2-gesture-control', daemon=True)
            self._thread.start()
            token = self._token
        return dict(self.status(), lease_token=token)

    def heartbeat(self, token):
        with self._lock:
            if not self._token or not secrets.compare_digest(token, self._token) or self._stop.is_set():
                raise GestureControlError('Gesture session expired. Start a new session.')
            # An expired lease cannot be revived by a delayed request.
            if time.monotonic() - self._lease_at > LEASE_SECONDS:
                self._stop.set()
                raise GestureControlError('Gesture session expired. Start a new session.')
            self._lease_at = time.monotonic()
        return self.status()

    def _run(self, policy, required_fsm_id=None):
        def target(dt):
            with self._lock:
                expired = time.monotonic() - self._lease_at > LEASE_SECONDS
            if expired:
                with self._lock:
                    self._label = 'Stopped: browser connection expired'
                self._stop.set()
                return None
            camera = self.camera.status()
            if camera.get('conflicting_controllers'):
                raise GestureControlError('An external ROS2 controller appeared. Gesture control stopped.')
            if not camera.get('running') or not camera.get('gesture_running'):
                raise GestureControlError('ROS2 camera or recognition process stopped.')
            velocity = policy.update(self.camera.gesture(), now=time.monotonic(), wall_now=time.time())
            with self._lock:
                self._label = policy.label
                self._velocity = velocity
            return velocity

        try:
            if self._dry_run:
                while not self._stop.is_set():
                    if target(0.05) is None:
                        break
                    self._stop.wait(0.05)
            else:
                options = {'required_fsm_id': required_fsm_id} if required_fsm_id is not None else {}
                self.controller.stream_velocity(target, stop_event=self._stop, recheck_locomotion=True, **options)
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
                self._label = 'Fault: stopped; restart explicitly'
        finally:
            self.camera.release('gesture_motion')
            if required_fsm_id is not None:
                try:
                    self.camera.stop_gesture()
                except Exception as exc:
                    with self._lock:
                        self._error = self._error or str(exc)
            with self._lock:
                self._velocity = ZERO
                self._token = None
                if not self._error and self._label != 'Stopped: browser connection expired':
                    self._label = 'Stopped'

    def stop(self):
        self._stop.set()
        return self.status()

    def shutdown(self):
        self.stop()
        if self._thread is not None:
            self._thread.join(timeout=5.0)

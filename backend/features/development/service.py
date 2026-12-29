"""Web supervisor for the repository's R1 controller. No DDS activity on import."""
import importlib.util
import os
import subprocess
import threading
import time
from pathlib import Path

from backend.core.paths import PROJECT_ROOT as ROOT
from backend.infrastructure.dds.telemetry_subscriber import LatestTelemetrySubscriber
from backend.infrastructure.dds.unitree_dds import UNITREE_DDS_INIT_LOCK
from backend.shared.control.service import FSM_NAMES

CONTROLLER = ROOT / 'controllers/unitree_r1/deploy/robots/r1'
spec = importlib.util.spec_from_file_location('r1_web_switcher', CONTROLLER / 'switch_controller.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
ACTIONS = {
    'passive': ('WEB_PASSIVE', {'FixStand'}, 'Passive'),
    'crouch_walk': ('WEB_CROUCH_WALK', {'Velocity'}, 'Mimic_CrouchWalk'),
    'stand': ('WEB_STAND', {'Passive', 'Velocity'}, 'FixStand'),
    'velocity': ('WEB_VELOCITY', {'FixStand', 'Mimic_OneLeg', 'Mimic_CrouchWalk'}, 'Velocity'),
    'one_leg': ('WEB_ONE_LEG', {'Velocity'}, 'Mimic_OneLeg'),
    'sit_down': ('WEB_SIT_DOWN', {'Velocity'}, 'Mimic_SitDown'),
    'stand_up': ('WEB_STAND_UP', {'SeatHold'}, 'Mimic_StandUp'),
    'exercise': ('WEB_EXERCISE', {'Velocity'}, 'Mimic_Exercise'),
}


class DevelopmentService:
    def __init__(self, firmware_mode=None):
        if firmware_mode is None:
            from backend.shared.control.service import RobotControlService
            firmware_mode = RobotControlService().mode
        self.firmware_mode = firmware_mode
        self._last_firmware_fsm_id = None
        self._last_status = None
        self.switcher = None
        self.subscribers = []
        self.lock = threading.Lock()
        self.interface = os.getenv('UNITREE_NETWORK_INTERFACE', '').strip()
        self.binary = Path(os.getenv('UNITREE_DEVELOPMENT_BINARY', str(CONTROLLER / 'build/r1_ctrl'))).resolve()

    def _init(self):
        if self.switcher:
            return
        if not self.interface:
            raise RuntimeError('UNITREE_NETWORK_INTERFACE is not configured.')
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        with UNITREE_DDS_INIT_LOCK:
            ChannelFactoryInitialize(0, self.interface)
            msc = MotionSwitcherClient()
            msc.SetTimeout(3.0)
            msc.Init()
            switcher = module.Switcher(msc, self.binary, 12.0)
            for topic, kind, callback in [('rt/lowstate', LowState_, switcher.on_state), ('rt/lowcmd', LowCmd_, switcher.on_cmd)]:
                # LowState is near 1 kHz. Keep the latest sample in native DDS;
                # callbacks on every sample can starve RPC response delivery.
                # Delayed observation of lowcmd remains conservative for the
                # quiet-channel check: the timestamp moves later, never earlier.
                subscriber = LatestTelemetrySubscriber(topic, kind, interval=0.05)
                subscriber.Init(callback)
                self.subscribers.append(subscriber)
            self.switcher = switcher
        time.sleep(1.0)

    def _check_binary(self):
        if not self.binary.is_file():
            raise RuntimeError('Build r1_ctrl first: controller binary is missing.')
        help_result = subprocess.run([str(self.binary), '--help'], capture_output=True, text=True, timeout=5, check=True)
        if not all(token in help_result.stdout for token in ('WEB_PASSIVE', 'WEB_CROUCH_WALK', 'WEB_SIT_DOWN', 'WEB_STAND_UP', 'WEB_EXERCISE')):
            raise RuntimeError('Rebuild r1_ctrl with the web command protocol.')

    def _status(self):
        s = self.switcher
        if s is None:
            return dict(owner='unknown', state='UNKNOWN', available_actions=[], available_switches=[], configured=bool(self.interface), binary_exists=self.binary.is_file())
        name = s.mode()
        alive = s.process is not None and s.process.poll() is None
        with s.lock:
            state = s.fsm_state
            fresh = time.monotonic() - s.last_state < 1.0 and time.monotonic() - s.last_cmd < 0.5
        owned = alive and s.ready.is_set() and name == '' and fresh and not s.return_pending
        owner = 'r1_control' if owned else ('firmware' if name == 'ai' and not alive else 'unknown')
        firmware_fsm_id = None
        state_error = None
        if owner == 'firmware':
            try:
                mode = self.firmware_mode()
                if not mode.get('stale', True) and not mode.get('control_busy', True):
                    firmware_fsm_id = mode.get('fsm_id')
                    self._last_firmware_fsm_id = firmware_fsm_id
                elif isinstance(mode.get('fsm_id'), int):
                    self._last_firmware_fsm_id = mode['fsm_id']
            except Exception as exc:
                state_error = str(exc)  # Display the problem without authorizing a handover.
        switches = []
        if owner == 'firmware' and firmware_fsm_id == 0 and self.binary.is_file() and s.mode() == 'ai':
            switches = ['r1_control']
        elif owner == 'r1_control' and state == 'Passive':
            switches = ['firmware']
        display_state = state if owned else (FSM_NAMES.get(self._last_firmware_fsm_id, 'UNKNOWN') if owner == 'firmware' else 'UNKNOWN')
        return dict(firmware_fsm_id=firmware_fsm_id, firmware_mode=name, state_stale=owner == 'firmware' and firmware_fsm_id is None, state_error=state_error,
                    available_switches=switches, owner=owner, state=display_state, configured=True, binary_exists=self.binary.is_file(),
                    available_actions=[key for key, (_, sources, _) in ACTIONS.items() if owned and state in sources])

    def status(self):
        if not self.lock.acquire(blocking=False):
            if self._last_status:
                return dict(self._last_status, available_actions=[], available_switches=[], busy=True, state_stale=True)
            return dict(owner='unknown', state='UNKNOWN', available_actions=[], available_switches=[], busy=True, state_stale=True)
        try:
            if self.interface:
                self._init()
            result = self._status()
            self._last_status = result
            return result
        finally:
            self.lock.release()

    def execute(self, action):
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('A development command is still running.')
        try:
            self._init()
            s = self.switcher
            if action in {'firmware', 'r1_control'} and action not in self._status()['available_switches']:
                raise RuntimeError('Switch requires R1 Control in Passive to return to firmware, or firmware in confirmed Zero Torque (FSM 0) to enter R1 Control.')
            if action == 'firmware':
                s.firmware()
            elif action == 'r1_control':
                if s.process is not None:
                    raise RuntimeError('Controller already exists; inspect status or return to firmware first.')
                self._check_binary()
                if 'r1_control' not in self._status()['available_switches']:
                    raise RuntimeError('Firmware must still be in Zero Torque (FSM 0) before takeover.')
                try:
                    s.takeover(self.interface)
                except Exception:
                    # A partial takeover can leave firmware released or a process alive.
                    s.return_pending = True
                    raise
            elif action in ACTIONS:
                if action not in self._status()['available_actions']:
                    raise RuntimeError('Action is unavailable in the current controller state.')
                command, _, target = ACTIONS[action]
                s.process.stdin.write(command + '\n')
                s.process.stdin.flush()
                deadline = time.monotonic() + 6
                while time.monotonic() < deadline:
                    status = self._status()
                    if status['owner'] != 'r1_control':
                        raise RuntimeError('Controller ownership or telemetry was lost.')
                    if status['state'] == target:
                        return status
                    time.sleep(0.05)
                raise RuntimeError('Transition was not confirmed. Check live status before retrying; rebuild r1_ctrl if necessary.')
            else:
                raise RuntimeError('Unknown development action.')
            return self._status()
        finally:
            self.lock.release()

    def shutdown(self):
        try:
            if self.switcher and (self.switcher.process is not None or self.switcher.return_pending):
                self.execute('firmware')
        finally:
            for subscriber in self.subscribers:
                subscriber.Close()
            self.subscribers.clear()

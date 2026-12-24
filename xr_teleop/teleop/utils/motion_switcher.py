"""Quest thumbsticks -> Unitree R1 locomotion velocity (sport service, R1 LocoClient)."""


class R1LocoClientWrapper:
    """Velocity commands for Unitree R1 locomotion (sport service, R1 LocoClient)."""
    # Defaults match the Robot Hub Console buttons (backend/shared/control/service.py:
    # LINEAR_SPEED, LATERAL_SPEED, TURN_SPEED_RAD_S). Robot Hub passes those
    # values on the command line, so the Console settings stay the source.
    MAX_VX, MAX_VY, MAX_VYAW, DEADZONE = 0.5, 0.4, 1.0, 0.12

    def __init__(self, max_vx=MAX_VX, max_vy=MAX_VY, max_vyaw=MAX_VYAW, deadzone=DEADZONE):
        for name, value in (("max_vx", max_vx), ("max_vy", max_vy), ("max_vyaw", max_vyaw)):
            if not 0.0 < value <= 2.0:
                raise ValueError(f"{name} must be > 0 and <= 2.0, got {value}")
        from unitree_sdk2py.r1.loco.r1_loco_client import LocoClient as R1LocoClient
        self.client = R1LocoClient()
        self.client.SetTimeout(0.05)
        self.client.Init()
        self.max_vx, self.max_vy, self.max_vyaw, self.deadzone = max_vx, max_vy, max_vyaw, deadzone
        self._moving = False

    def _dz(self, v):
        return 0.0 if abs(v) < self.deadzone else (abs(v) - self.deadzone) / (1 - self.deadzone) * (1 if v > 0 else -1)

    def MoveFromSticks(self, left_xy, right_xy):
        """Quest sticks: left y = forward/back, left x = sideways, right x = turn. (y is -1 when pushed forward)"""
        vx = -self._dz(left_xy[1]) * self.max_vx
        vy = -self._dz(left_xy[0]) * self.max_vy
        vyaw = -self._dz(right_xy[0]) * self.max_vyaw
        if vx == 0.0 and vy == 0.0 and vyaw == 0.0:
            if self._moving:
                self.Stop()
            return 0.0, 0.0, 0.0
        self._moving = True
        self.client.Move(vx, vy, vyaw, continous_move=False)
        return vx, vy, vyaw

    def Stop(self):
        self._moving = False
        try:
            self.client.StopMove()
        except Exception:
            pass

    def Damp(self):
        self.client.Damp()

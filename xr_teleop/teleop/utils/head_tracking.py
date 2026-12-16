"""Convert a Quest view direction into relative R1 A5 neck angles."""

import math

import numpy as np


HEAD_POSE_MAX_AGE = 0.25
# Symmetric joint limits in r1_a5.urdf, in motor order (29 pitch, 30 yaw).
HEAD_LIMITS = (0.62832, 2.0071)


def validate_head_pose(pitch, yaw):
    pitch_limit, yaw_limit = HEAD_LIMITS
    if not (abs(pitch) <= pitch_limit and abs(yaw) <= yaw_limit):
        raise ValueError(f"Pitch must be within ±{pitch_limit} rad and yaw within ±{yaw_limit} rad.")


class RelativeHeadTracking:
    def __init__(self):
        self.reference = None

    def update(self, pose, received_at, now):
        if received_at <= 0 or not 0 <= now - received_at <= HEAD_POSE_MAX_AGE:
            return None

        # TeleVuer supplies +X forward, +Y left, +Z up in the robot basis.
        # The neck motors use +pitch down and +yaw left. Looking direction
        # comes from the forward axis, so tilting around it has no effect.
        forward, left, up = pose[:3, 0]
        horizontal = math.hypot(forward, left)
        if not np.all(np.isfinite(pose)) or horizontal < 1e-3:
            return None
        pitch = math.atan2(-up, horizontal)
        yaw = math.atan2(left, forward)

        if self.reference is None:
            self.reference = (pitch, yaw)
        pitch_ref, yaw_ref = self.reference
        return pitch - pitch_ref, math.remainder(yaw - yaw_ref, math.tau)

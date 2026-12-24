from __future__ import annotations

import typing as _typing38
from typing import Literal

from pydantic import BaseModel, Field


class ControlRequest(BaseModel):
    action: Literal[
        "stance",
        "zero_torque",
        "enable",
        "disable",
        "forward",
        "backward",
        "left",
        "right",
        "turn_left",
        "turn_right",
        "stop",
        "lie_to_stand",
        "stand_to_lie",
        "crankshaft_start",
        "crankshaft_stop",
        "teleoperation_stop",
    ]
    arm: Literal["left", "right", "both"] = "right"
    speed_deg_s: float = Field(default=120.0, ge=100.0, le=150.0)
    hold_seconds: float = Field(default=0.05, ge=0.05, le=0.5)


class ArmActionRequest(BaseModel):
    action_id: int = Field(ge=0)


class ManualArmRequest(BaseModel):
    action: Literal["apply", "heartbeat", "stop", "speed"]
    joints: _typing38.Dict[str, float] = Field(default_factory=dict)
    speed_deg_s: _typing38.Optional[float] = None


class GripperRequest(BaseModel):
    action: Literal["open", "close", "status", "set"]
    side: Literal["left", "right"] = "right"
    # Per-side cap (right 50%, left 100%) is checked in backend.shared.control.gripper.
    opening_percent: _typing38.Optional[float] = Field(default=None, ge=0, le=100, allow_inf_nan=False)

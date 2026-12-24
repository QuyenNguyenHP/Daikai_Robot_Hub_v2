from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field


class GestureStartRequest(BaseModel):
    dry_run: bool = True
    linear_speed: float = Field(default=0.2, gt=0, le=0.5)
    turn_speed: float = Field(default=0.4, gt=0, le=0.8)


class GestureHeartbeatRequest(BaseModel):
    lease_token: str = Field(min_length=16, max_length=100)


class HandControlRequest(BaseModel):
    linear_speed: float = Field(default=0.4, gt=0, le=0.5)
    turn_speed: float = Field(default=0.4, gt=0, le=0.8)


class AutoWalkRequest(BaseModel):
    mode: Literal["avoid", "follow_marker"] = "avoid"
    follow_distance_m: float = Field(default=0.6, ge=0.6, le=3.0)
    forward_steps: int = Field(default=2, ge=1, le=100)
    max_right_turns: int = Field(default=10, ge=1, le=20)
    clearance_m: float = Field(default=0.5, ge=0.3, le=5.0)
    forward_speed_m_s: float = Field(default=0.4, gt=0.0, le=0.5)
    turn_speed_rad_s: float = Field(default=1.0, gt=0.0, le=1.0)

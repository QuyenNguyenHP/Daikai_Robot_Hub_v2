from __future__ import annotations

import typing as _typing38
from typing import Literal

from pydantic import BaseModel, Field


class CameraSourceRequest(BaseModel):
    source: Literal["stereo", "d415"]


class StereoClassesRequest(BaseModel):
    classes: _typing38.List[str] = Field(min_length=1, max_length=30)


class DevelopmentCommand(BaseModel):
    action: Literal["firmware", "r1_control", "stand", "velocity", "one_leg", "sit_down", "stand_up", "passive", "crouch_walk", "exercise"]

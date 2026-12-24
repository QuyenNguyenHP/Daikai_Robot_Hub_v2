from __future__ import annotations

from typing import Literal

from pydantic import BaseModel


class Ros2StartRequest(BaseModel):
    external_camera: bool = False
    profile: Literal['rgb_depth', 'rgb_depth_30', 'hand_rgb'] = 'rgb_depth'

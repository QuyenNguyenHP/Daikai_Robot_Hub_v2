from __future__ import annotations

import typing as _typing38
from typing import List, Literal

from pydantic import BaseModel, Field


class LidarModeRequest(BaseModel):
    mode: Literal['off', 'mapping', 'navigation']
    map_name: _typing38.Optional[str] = Field(default=None, max_length=40)
    initial_x: float = Field(default=0.0, ge=-500, le=500)
    initial_y: float = Field(default=0.0, ge=-500, le=500)
    initial_yaw: float = Field(default=0.0, ge=-7, le=7)
    auto_localize: bool = True


class LidarMapSaveRequest(BaseModel):
    name: str = Field(min_length=1, max_length=40)


class KeepoutZone(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class LidarZonesRequest(BaseModel):
    zones: List[KeepoutZone] = Field(default_factory=list, max_length=50)


class LidarMapSaveAsRequest(BaseModel):
    new_name: str = Field(min_length=1, max_length=40)
    # base64 of the uint8 pixels, row 0 at the top (0 wall, 205 unknown, 254 free)
    pixels: str = Field(min_length=4, max_length=22_000_000)
    zones: _typing38.Optional[List[KeepoutZone]] = Field(default=None, max_length=50)
    # Same layout, 0 = low obstacle, 254 = nothing; None copies them from the source map.
    low_obstacles: _typing38.Optional[str] = Field(default=None, min_length=4, max_length=22_000_000)


class LidarLowObstaclesRequest(BaseModel):
    low_obstacles: str = Field(min_length=4, max_length=22_000_000)


class LidarGateRequest(BaseModel):
    enabled: _typing38.Optional[bool] = None
    front_stop_m: _typing38.Optional[float] = None
    depth_front_stop_m: _typing38.Optional[float] = None
    rear_stop_m: _typing38.Optional[float] = None
    side_stop_m: _typing38.Optional[float] = None
    margin_m: _typing38.Optional[float] = None
    footprint_front_m: _typing38.Optional[float] = None
    footprint_rear_m: _typing38.Optional[float] = None
    footprint_half_width_m: _typing38.Optional[float] = None
    min_points: _typing38.Optional[int] = None
    max_age_s: _typing38.Optional[float] = None


class PoseRequest(BaseModel):
    x: float = Field(ge=-500, le=500)
    y: float = Field(ge=-500, le=500)
    yaw: float = Field(ge=-7, le=7)


class NavigationGoalRequest(PoseRequest):
    max_linear: float = Field(default=0.4, gt=0, le=0.5)
    max_turn: float = Field(default=1.0, gt=0, le=1.0)


class PathPoint(BaseModel):
    x: float = Field(ge=-500, le=500)
    y: float = Field(ge=-500, le=500)


class NavigationPathCheckRequest(BaseModel):
    points: List[PathPoint] = Field(min_length=1, max_length=50)
    # None: keep the direction in which the robot arrives.
    yaw: _typing38.Optional[float] = Field(default=None, ge=-7, le=7)


class NavigationPathRequest(NavigationPathCheckRequest):
    max_linear: float = Field(default=0.4, gt=0, le=0.5)
    max_turn: float = Field(default=1.0, gt=0, le=1.0)


class NavigationHeartbeatRequest(BaseModel):
    lease_token: str = Field(min_length=16, max_length=100)

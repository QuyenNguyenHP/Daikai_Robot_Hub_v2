from __future__ import annotations

from pydantic import BaseModel, Field


class DepthMountRequest(BaseModel):
    # Camera position ahead of the robot centre (metres).
    forward_m: float = Field(ge=-0.5, le=0.5)

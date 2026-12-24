from __future__ import annotations

import typing as _typing38
from typing import Literal

from pydantic import BaseModel


class TeleoperationStartRequest(BaseModel):
    input_mode: Literal["controller"] = "controller"
    # Quest view: [] disables video. None defaults to D415 + gripper.
    cameras: _typing38.Optional[_typing38.List[str]] = None

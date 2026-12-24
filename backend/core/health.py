from __future__ import annotations

import typing as _typing38

from fastapi import APIRouter, Request

from backend.core.dependencies import robot_audio, robot_battery, robot_control

router = APIRouter()


@router.get("/api/health")
def health(request: Request) -> _typing38.Dict[str, object]:
    return {
        "status": "ok",
        "robot_battery": robot_battery(request).status(),
        "robot_control": robot_control(request).status(),
        "robot_audio": robot_audio(request).status(),
    }

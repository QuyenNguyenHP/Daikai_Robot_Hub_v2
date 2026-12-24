from __future__ import annotations

import typing as _typing38

from fastapi import APIRouter, HTTPException, Request

from backend.core.dependencies import robot_services
from backend.core.errors import (
    RobotServiceBusyError,
    RobotServiceError,
    RobotServiceProtectedError,
)
from backend.features.system_services.schemas import ServiceSwitchRequest

router = APIRouter()


@router.get("/api/robot/services")
def list_robot_services(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_services(request).list()
    except RobotServiceBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotServiceError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/services/switch")
def switch_robot_service(
    request: Request,
    payload: ServiceSwitchRequest,
) -> _typing38.Dict[str, object]:
    try:
        return robot_services(request).switch(payload.name, payload.enabled)
    except (RobotServiceBusyError, RobotServiceProtectedError) as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotServiceError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error

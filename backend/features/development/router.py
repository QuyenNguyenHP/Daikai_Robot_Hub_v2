from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request
from starlette.concurrency import run_in_threadpool

from backend.shared.control.coordination import (
    gesture_running,
    motion_start_lock,
    navigation_running,
)
from backend.shared.vision.schemas import DevelopmentCommand

router = APIRouter()


@router.get("/api/development/status")
async def development_status(request: Request):
    try:
        return await run_in_threadpool(request.app.state.robot_development.status)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


@router.post("/api/development/control")
async def development_control(command: DevelopmentCommand, request: Request):
    try:
        def execute():
            state = request.app.state
            with motion_start_lock(request):
                if gesture_running(request):
                    raise RuntimeError('Stop gesture control before using Development controls.')
                if navigation_running(request):
                    raise RuntimeError('Stop lidar navigation before using Development controls.')
                if command.action == "r1_control":
                    if state.robot_auto_walk.status().get("running"):
                        raise RuntimeError("Stop autonomous walking before switching controller.")
                    if state.robot_control.status().get("polishing_active"):
                        raise RuntimeError("Stop polishing before switching controller.")
                    if state.robot_teleoperation.status().get("running"):
                        raise RuntimeError("Stop teleoperation before switching controller.")
                return state.robot_development.execute(command.action)
        return await run_in_threadpool(execute)
    except Exception as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc

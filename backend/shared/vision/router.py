from __future__ import annotations

import asyncio
import typing as _typing38
from typing import Literal

from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import StreamingResponse

from backend.core.dependencies import (
    robot_stereo_detection,
    video_streaming,
)
from backend.shared.control.coordination import navigation_running
from backend.shared.vision.schemas import CameraSourceRequest, StereoClassesRequest
from backend.shared.vision.stereo_detection import (
    RobotStereoDetectionService,
    RobotStereoError,
    RobotStereoStateError,
)

router = APIRouter()


@router.post("/api/robot/stereo/camera-source")
def set_robot_camera_source(request: Request, payload: CameraSourceRequest) -> _typing38.Dict[str, object]:
    try:
        with request.app.state.camera_start_lock:
            if navigation_running(request):
                raise RobotStereoStateError("Stop navigation before changing camera.")
            detector = robot_stereo_detection(request)
            detector.set_camera_source(payload.source)
            return detector.status()
    except RobotStereoError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


@router.get("/api/robot/stereo/status")
def robot_stereo_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_stereo_detection(request).status()


@router.websocket("/api/robot/stereo/ws")
async def robot_stereo_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    detector: RobotStereoDetectionService = websocket.app.state.robot_stereo_detection
    try:
        while True:
            await websocket.send_json(detector.status())
            await asyncio.sleep(0.5)
    except (WebSocketDisconnect, RuntimeError):
        # RuntimeError is raised when the ASGI server has already closed the
        # connection before the next status update is sent.
        return


@router.post("/api/robot/stereo/start")
def start_robot_stereo(request: Request) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    try:
        with request.app.state.camera_start_lock:
            if video_streaming(request).status()["running"]:
                raise HTTPException(status_code=409, detail="Stop the video viewer before starting object distance detection.")
            detector.start()
    except RobotStereoError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    return detector.status()


@router.post("/api/robot/stereo/start/{view}")
def start_robot_stereo_view(
    request: Request,
    view: Literal["detection", "left", "right", "depth"],
) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    try:
        with request.app.state.camera_start_lock:
            if video_streaming(request).status()["running"]:
                raise HTTPException(status_code=409, detail="Stop the video viewer before starting a stereo monitor.")
            detector.start(view)
    except RobotStereoError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    return detector.status()


@router.post("/api/robot/stereo/stop")
async def stop_robot_stereo(request: Request) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    detector.stop()
    return detector.status()


@router.post("/api/robot/stereo/stop/{view}")
async def stop_robot_stereo_view(
    request: Request,
    view: Literal["detection", "left", "right", "depth"],
) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    detector.stop(view)
    return detector.status()


@router.post("/api/robot/stereo/classes")
def set_robot_stereo_classes(
    request: Request,
    payload: StereoClassesRequest,
) -> _typing38.Dict[str, object]:
    try:
        return robot_stereo_detection(request).set_classes(payload.classes)
    except RobotStereoStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotStereoError as error:
        raise HTTPException(status_code=422, detail=str(error)) from error


@router.get("/api/robot/stereo/stream/{view}")
def robot_stereo_stream(
    request: Request,
    view: Literal["detection", "left", "right", "depth"],
) -> StreamingResponse:
    detector = robot_stereo_detection(request)
    return StreamingResponse(
        detector.mjpeg_stream(view),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )

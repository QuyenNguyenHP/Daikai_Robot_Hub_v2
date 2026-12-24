from __future__ import annotations

import asyncio
import typing as _typing38

from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import StreamingResponse

from backend.core.dependencies import (
    robot_services,
    robot_stereo_detection,
    video_streaming,
)
from backend.core.errors import RobotServiceBusyError, RobotServiceError
from backend.shared.camera.ros2_camera import Ros2CameraError
from backend.shared.camera.schemas import Ros2StartRequest
from backend.shared.camera.video_streaming import (
    VideoStreamingError,
    VideoStreamingStateError,
)
from backend.shared.control.coordination import gesture_running, motion_start_lock

router = APIRouter()


@router.get("/api/video-stream/status")
def video_stream_status(request: Request) -> _typing38.Dict[str, object]:
    return video_streaming(request).status()


@router.post("/api/video-stream/start")
def start_video_stream(request: Request) -> _typing38.Dict[str, object]:
    try:
        services = robot_services(request).list().get("services", [])
        stereo_service = next(
            (item for item in services if item.get("name") == "stereo_patch_pc1"),
            None,
        )
        if stereo_service is None:
            raise VideoStreamingStateError(
                "Required robot service 'stereo_patch_pc1' was not reported."
            )
        if not stereo_service.get("enabled"):
            raise VideoStreamingStateError(
                "Turn on robot service 'stereo_patch_pc1' before streaming."
            )
        with request.app.state.camera_start_lock:
            if robot_stereo_detection(request).status()["running"]:
                raise VideoStreamingStateError("Stop object distance detection before starting the video viewer.")
            return video_streaming(request).start()
    except RobotServiceBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotServiceError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except VideoStreamingStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VideoStreamingError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.get("/api/video-stream/feed")
def video_stream_feed(request: Request) -> StreamingResponse:
    try:
        stream = video_streaming(request).stream()
        first_chunk = next(stream)
    except VideoStreamingStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VideoStreamingError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error

    def content():
        yield first_chunk
        yield from stream

    return StreamingResponse(
        content(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


@router.post("/api/video-stream/stop")
def stop_video_stream(request: Request) -> _typing38.Dict[str, object]:
    try:
        return video_streaming(request).stop()
    except VideoStreamingStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VideoStreamingError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


def ros2_status(request):
    return dict(request.app.state.ros2_camera.status(),
                motion=request.app.state.robot_gesture.status(),
                gesture=request.app.state.ros2_camera.gesture())


@router.get('/api/robot/ros2/status')
def get_ros2_status(request: Request):
    return ros2_status(request)


@router.websocket('/api/robot/ros2/ws')
async def ros2_websocket(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            state = websocket.app.state
            await websocket.send_json(dict(state.ros2_camera.status(), motion=state.robot_gesture.status(),
                                           gesture=state.ros2_camera.gesture()))
            await asyncio.sleep(0.5)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.post('/api/robot/ros2/start')
def start_ros2_camera(request: Request, payload: Ros2StartRequest):
    try:
        with request.app.state.camera_start_lock:
            request.app.state.ros2_camera.start(external=payload.external_camera, profile=payload.profile)
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


@router.post('/api/robot/ros2/stop')
def stop_ros2_camera(request: Request):
    try:
        with request.app.state.camera_start_lock:
            if gesture_running(request):
                raise Ros2CameraError('Stop gesture control first.')
            request.app.state.ros2_camera.stop()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/ros2/gesture/start')
def start_ros2_gesture(request: Request):
    try:
        with request.app.state.camera_start_lock:
            request.app.state.ros2_camera.start_gesture()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/ros2/gesture/stop')
def stop_ros2_gesture(request: Request):
    try:
        with motion_start_lock(request), request.app.state.camera_start_lock:
            request.app.state.ros2_camera.stop_gesture()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.get('/api/robot/ros2/gesture/feed')
def ros2_gesture_feed(request: Request):
    if not request.app.state.ros2_camera.status()['gesture_running']:
        raise HTTPException(status_code=409, detail='Start hand recognition first.')
    return StreamingResponse(request.app.state.ros2_camera.gesture_stream(),
                             media_type='multipart/x-mixed-replace; boundary=frame',
                             headers={'Cache-Control': 'no-store'})

from __future__ import annotations

import asyncio
import typing as _typing38

from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect

from backend.core.dependencies import (
    robot_auto_walk,
    robot_control,
    robot_teleoperation,
)
from backend.features.robot_navigation.auto_walk import (
    RobotAutoWalkError,
    RobotAutoWalkService,
)
from backend.features.robot_navigation.gesture import GestureControlError
from backend.features.robot_navigation.schemas import (
    AutoWalkRequest,
    GestureHeartbeatRequest,
    GestureStartRequest,
    HandControlRequest,
)
from backend.shared.camera.ros2_camera import Ros2CameraError
from backend.shared.control.coordination import (
    gesture_running,
    motion_start_lock,
    navigation_running,
)
from backend.shared.control.service import RobotControlError

router = APIRouter()


@router.post('/api/robot/gesture-control/start')
def start_gesture_control(request: Request, payload: GestureStartRequest):
    try:
        with motion_start_lock(request), request.app.state.camera_start_lock:
            if robot_auto_walk(request).status()['running'] or robot_teleoperation(request).status()['running'] or navigation_running(request):
                raise GestureControlError('Stop autonomous walking, navigation and teleoperation first.')
            control = robot_control(request).status()
            if control.get('busy') or control.get('polishing_active'):
                raise GestureControlError('Another robot control command is running.')
            development = getattr(request.app.state, 'robot_development', None)
            switcher = getattr(development, 'switcher', None)
            if not payload.dry_run and switcher is not None and (
                    switcher.process is not None or switcher.return_pending):
                raise GestureControlError('Return Development control to firmware before gesture movement.')
            # All hardware writes still pass live FSM and arm gates in stream_velocity.
            return request.app.state.robot_gesture.start(**payload.dict())
    except (GestureControlError, Ros2CameraError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/gesture-control/heartbeat')
def gesture_control_heartbeat(request: Request, payload: GestureHeartbeatRequest):
    try:
        return request.app.state.robot_gesture.heartbeat(payload.lease_token)
    except GestureControlError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/hand-control/enable')
def enable_hand_control(request: Request, payload: HandControlRequest):
    try:
        with motion_start_lock(request), request.app.state.camera_start_lock:
            state = request.app.state
            if (gesture_running(request) or navigation_running(request) or state.robot_auto_walk.status()['running']
                    or state.robot_teleoperation.status()['running']):
                raise GestureControlError('Stop other movement sessions before enabling Hand Control.')
            control = state.robot_control.status()
            if control.get('busy') or control.get('polishing_active'):
                raise GestureControlError('Another robot control command is running.')
            switcher = getattr(state.robot_development, 'switcher', None)
            if switcher is not None and (switcher.process is not None or switcher.return_pending):
                raise GestureControlError('Return Development control to firmware first.')
            if not state.ros2_camera.status()['connected']:
                raise GestureControlError('Enable the ROS2 camera in System Services and wait for fresh images.')
            state.robot_control.confirm_hand_control_mode()
            already_running = state.ros2_camera.status().get('gesture_running', False)
            state.ros2_camera.start_gesture()
            try:
                return state.robot_gesture.start(dry_run=False, required_fsm_id=811, **payload.dict())
            except Exception:
                if not already_running:
                    state.ros2_camera.stop_gesture()
                raise
    except (GestureControlError, Ros2CameraError, RobotControlError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/gesture-control/stop')
async def stop_gesture_control(request: Request):
    return request.app.state.robot_gesture.stop()


@router.get("/api/robot/auto-walk/status")
def robot_auto_walk_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_auto_walk(request).status()


@router.websocket("/api/robot/auto-walk/ws")
async def robot_auto_walk_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    service: RobotAutoWalkService = websocket.app.state.robot_auto_walk
    try:
        while True:
            await websocket.send_json(service.status())
            await asyncio.sleep(0.2)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.post("/api/robot/auto-walk/start")
def start_robot_auto_walk(request: Request, payload: AutoWalkRequest) -> _typing38.Dict[str, object]:
    try:
        with motion_start_lock(request), request.app.state.camera_start_lock:
            if gesture_running(request):
                raise RobotAutoWalkError('Stop gesture control before autonomous walking.')
            if robot_teleoperation(request).status()['running']:
                raise RobotAutoWalkError('Stop teleoperation before autonomous walking.')
            if navigation_running(request):
                raise RobotAutoWalkError('Stop lidar navigation before autonomous walking.')
            return robot_auto_walk(request).start(**payload.dict())
    except RobotAutoWalkError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


@router.post("/api/robot/auto-walk/stop")
async def stop_robot_auto_walk(request: Request) -> _typing38.Dict[str, object]:
    return robot_auto_walk(request).stop()

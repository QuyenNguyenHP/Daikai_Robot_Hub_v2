from __future__ import annotations

import asyncio
import base64

import numpy as np
from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect
from starlette.concurrency import run_in_threadpool

from backend.features.lidar_slam.drawn_path import PathError
from backend.features.lidar_slam.navigation import NavigationError
from backend.features.lidar_slam.schemas import (
    LidarGateRequest,
    LidarLowObstaclesRequest,
    LidarMapSaveAsRequest,
    LidarMapSaveRequest,
    LidarModeRequest,
    LidarZonesRequest,
    NavigationGoalRequest,
    NavigationHeartbeatRequest,
    NavigationPathCheckRequest,
    NavigationPathRequest,
    PoseRequest,
)
from backend.features.lidar_slam.service import Ros2LidarError, Ros2LidarService
from backend.shared.control.coordination import (
    motion_start_lock,
    navigation_running,
)

router = APIRouter()


def ros2_lidar(request: Request) -> Ros2LidarService:
    return request.app.state.ros2_lidar


def lidar_payload(state, include_points=False):
    return dict(state.ros2_lidar.status(include_points=include_points),
                motion=state.robot_navigation.status())


@router.get('/api/robot/lidar/status')
def get_lidar_status(request: Request):
    return lidar_payload(request.app.state)


@router.websocket('/api/robot/lidar/ws')
async def lidar_websocket(websocket: WebSocket):
    await websocket.accept()
    state = websocket.app.state
    try:
        while True:
            payload = await run_in_threadpool(lidar_payload, state, True)
            await websocket.send_json(payload)
            await asyncio.sleep(0.2)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.post('/api/robot/lidar/start')
def start_lidar(request: Request):
    try:
        ros2_lidar(request).start()
        return lidar_payload(request.app.state)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/lidar/stop')
def stop_lidar(request: Request):
    # Stopping disarms the gate, so autonomous motion must end first.
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop navigation before stopping the lidar.')
    ros2_lidar(request).stop()
    return lidar_payload(request.app.state)


@router.post('/api/robot/lidar/mode')
def set_lidar_mode(request: Request, payload: LidarModeRequest):
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop the navigation session before changing mode.')
    try:
        ros2_lidar(request).set_mode(payload.mode, payload.map_name,
                                     (payload.initial_x, payload.initial_y, payload.initial_yaw),
                                     auto_localize=payload.auto_localize)
        return lidar_payload(request.app.state)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/lidar/maps/save')
def save_lidar_map(request: Request, payload: LidarMapSaveRequest):
    try:
        return ros2_lidar(request).save_map(payload.name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.get('/api/robot/lidar/maps/{name}')
def get_lidar_map(request: Request, name: str):
    try:
        detail = ros2_lidar(request).map_detail(name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    images = {'pixels': detail.pop('pixels'),
              'low_obstacles': np.where(detail.pop('low_obstacles'), 0, 254).astype(np.uint8)}
    return dict(detail, **{key: base64.b64encode(image.tobytes()).decode('ascii') for key, image in images.items()})


def map_image(text, detail):
    """Pixels sent by the map editor for the map `detail`; ValueError when they are damaged."""
    raw = base64.b64decode(text, validate=True)
    if len(raw) != detail['width'] * detail['height']:
        raise Ros2LidarError('The edited map has a different size from %s.' % detail['name'])
    return np.frombuffer(raw, dtype=np.uint8).reshape(detail['height'], detail['width'])


@router.post('/api/robot/lidar/maps/{name}/save-as')
def save_lidar_map_as(request: Request, name: str, payload: LidarMapSaveAsRequest):
    # Map files only: no robot command. The source map is never changed.
    service = ros2_lidar(request)
    try:
        detail = service.map_detail(name)
        pixels = map_image(payload.pixels, detail)
        low = None if payload.low_obstacles is None else map_image(payload.low_obstacles, detail) < 128
        zones = None if payload.zones is None else [zone.dict() for zone in payload.zones]
        return service.save_map_as(name, payload.new_name, pixels, zones, low)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail='Invalid map pixels: %s' % exc) from exc
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.put('/api/robot/lidar/maps/{name}/zones')
def set_lidar_map_zones(request: Request, name: str, payload: LidarZonesRequest):
    try:
        return ros2_lidar(request).set_zones(name, [zone.dict() for zone in payload.zones])
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.put('/api/robot/lidar/maps/{name}/low-obstacles')
def set_lidar_map_low_obstacles(request: Request, name: str, payload: LidarLowObstaclesRequest):
    service = ros2_lidar(request)
    try:
        return service.set_low_obstacles(name, map_image(payload.low_obstacles, service.map_detail(name)) < 128)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail='Invalid low obstacles: %s' % exc) from exc
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.delete('/api/robot/lidar/maps/{name}')
def delete_lidar_map(request: Request, name: str):
    try:
        return ros2_lidar(request).delete_map(name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.get('/api/robot/lidar/low-obstacles')
def lidar_low_obstacles(request: Request):
    return ros2_lidar(request).low_obstacle_points()


@router.get('/api/robot/lidar/map.png')
def lidar_map_png(request: Request):
    from fastapi.responses import FileResponse
    path = ros2_lidar(request).map_png()
    if path is None:
        raise HTTPException(status_code=404, detail='No map yet.')
    return FileResponse(str(path), media_type='image/png', headers={'Cache-Control': 'no-store'})


@router.post('/api/robot/lidar/gate')
def set_lidar_gate(request: Request, payload: LidarGateRequest):
    values = {key: value for key, value in payload.dict().items() if value is not None}
    try:
        return {'settings': ros2_lidar(request).set_gate_settings(values)}
    except Ros2LidarError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@router.post('/api/robot/lidar/initial-pose')
def set_lidar_initial_pose(request: Request, payload: PoseRequest):
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop the navigation session before setting the pose.')
    try:
        ros2_lidar(request).set_initial_pose(payload.x, payload.y, payload.yaw)
        return lidar_payload(request.app.state)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/lidar/auto-localize')
def auto_localize_lidar(request: Request):
    # Localization only: sets amcl's initial pose, never moves the robot.
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop the navigation session before localizing.')
    try:
        result = ros2_lidar(request).auto_localize()
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return dict(lidar_payload(request.app.state), localization=result)


def start_session(request, start):
    """Run `start(navigation service)` when no other motion owns the robot."""
    try:
        with motion_start_lock(request):
            state = request.app.state
            if state.robot_teleoperation.status()['running']:
                raise NavigationError('Stop teleoperation before navigation.')
            control = state.robot_control.status()
            if control.get('busy') or control.get('polishing_active'):
                raise NavigationError('Another robot control command is running.')
            switcher = getattr(state.robot_development, 'switcher', None)
            if switcher is not None and (switcher.process is not None or switcher.return_pending):
                raise NavigationError('Return Development control to firmware first.')
            if state.ros2_lidar.localizing():
                raise NavigationError('Wait for localization on the map to finish.')
            # Live FSM, limits and the lidar gate are checked again in stream_velocity.
            return start(state.robot_navigation)
    except (NavigationError, Ros2LidarError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post('/api/robot/navigation/start')
def start_navigation(request: Request, payload: NavigationGoalRequest):
    return start_session(request, lambda navigation: navigation.start(
        payload.x, payload.y, payload.yaw, max_linear=payload.max_linear, max_turn=payload.max_turn))


@router.post('/api/robot/navigation/path/check')
def check_navigation_path(request: Request, payload: NavigationPathCheckRequest):
    # Read only: the path the robot would follow from here, or why it is refused.
    try:
        path = ros2_lidar(request).plan_path([(p.x, p.y) for p in payload.points], payload.yaw)
    except PathError as exc:
        return {'ok': False, 'reason': str(exc), 'at': exc.at}
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return dict(path, ok=True)


@router.post('/api/robot/navigation/path/start')
def start_navigation_path(request: Request, payload: NavigationPathRequest):
    return start_session(request, lambda navigation: navigation.start_path(
        [(p.x, p.y) for p in payload.points], payload.yaw,
        max_linear=payload.max_linear, max_turn=payload.max_turn))


@router.post('/api/robot/navigation/heartbeat')
def navigation_heartbeat(request: Request, payload: NavigationHeartbeatRequest):
    try:
        return request.app.state.robot_navigation.heartbeat(payload.lease_token)
    except NavigationError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.get('/api/robot/navigation/trace')
def navigation_trace(request: Request):
    # Read-only record of the last navigation session (commands, pose, IMU).
    return request.app.state.robot_navigation.trace()


@router.post('/api/robot/navigation/stop')
async def stop_navigation(request: Request):
    return request.app.state.robot_navigation.stop()

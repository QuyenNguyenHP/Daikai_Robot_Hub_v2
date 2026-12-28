"""D415 obstacle detection for navigation. Goals and paths: features/lidar_slam/router.py."""
from __future__ import annotations

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import FileResponse

from backend.features.lidar_slam.service import Ros2LidarError
from backend.features.robot_navigation.schemas import DepthMountRequest
from backend.shared.control.coordination import navigation_running

router = APIRouter()


def change_mount(request, change):
    # Never moves the robot, but it changes what a running session can see.
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop navigation before changing the D415 mount.')
    try:
        return change(request.app.state.ros2_lidar.depth)
    except (Ros2LidarError, ValueError, OSError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


def picture_response(request, name):
    path = request.app.state.ros2_lidar.depth.picture(name)
    if path is None:
        raise HTTPException(status_code=404, detail='No D415 picture yet.')
    return FileResponse(str(path), media_type='image/jpeg', headers={'Cache-Control': 'no-store'})


@router.get('/api/robot/navigation/depth.jpg')
def navigation_depth_picture(request: Request):
    return picture_response(request, 'depth.jpg')


@router.get('/api/robot/navigation/color.jpg')
def navigation_color_picture(request: Request):
    return picture_response(request, 'color.jpg')


@router.post('/api/robot/navigation/depth/calibrate')
def calibrate_navigation_depth(request: Request):
    return change_mount(request, lambda depth: depth.calibrate())


@router.post('/api/robot/navigation/depth/mount')
def set_navigation_depth_mount(request: Request, payload: DepthMountRequest):
    return change_mount(request, lambda depth: depth.set_forward(payload.forward_m))

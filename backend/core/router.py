from fastapi import FastAPI

from backend.core.health import router as health
from backend.features.console.router import router as console
from backend.features.development.router import router as development
from backend.features.lidar_slam.router import router as lidar_slam
from backend.features.monitor.router import router as monitor
from backend.features.robot_navigation.router import router as robot_navigation
from backend.features.system_services.router import router as system_services
from backend.features.teleoperation.gripper_camera import router as gripper_camera
from backend.features.teleoperation.router import router as teleoperation
from backend.shared.camera.router import router as camera
from backend.shared.control.router import router as control
from backend.shared.vision.router import router as vision


def register_routers(app: FastAPI) -> None:
    app.include_router(gripper_camera)
    app.include_router(health)
    app.include_router(monitor)
    app.include_router(control)
    app.include_router(camera)
    app.include_router(system_services)
    app.include_router(teleoperation)
    app.include_router(console)
    app.include_router(robot_navigation)
    app.include_router(vision)
    app.include_router(development)
    app.include_router(lidar_slam)

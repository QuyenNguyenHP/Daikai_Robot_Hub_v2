from __future__ import annotations

import asyncio
import typing as _typing38

from fastapi import APIRouter, Request, WebSocket, WebSocketDisconnect

from backend.core.dependencies import robot_battery
from backend.shared.telemetry.battery import RobotBatteryService

router = APIRouter()


@router.get("/api/robot/battery")
def robot_battery_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_battery(request).status()


@router.websocket("/api/robot/battery/ws")
async def robot_battery_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    battery: RobotBatteryService = websocket.app.state.robot_battery
    try:
        while True:
            await websocket.send_json(battery.status())
            await asyncio.sleep(1.0)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.get("/api/robot/imu")
def robot_imu_status(request: Request) -> _typing38.Dict[str, object]:
    return request.app.state.robot_imu.status()


@router.websocket("/api/robot/imu/ws")
async def robot_imu_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(websocket.app.state.robot_imu.status())
            await asyncio.sleep(0.2)
    except (WebSocketDisconnect, RuntimeError):
        return

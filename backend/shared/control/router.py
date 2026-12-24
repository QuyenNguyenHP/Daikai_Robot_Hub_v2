from __future__ import annotations

import asyncio
import typing as _typing38

from fastapi import APIRouter, HTTPException, Request, WebSocket, WebSocketDisconnect
from starlette.concurrency import run_in_threadpool

from backend.core.dependencies import robot_control, robot_teleoperation
from backend.core.errors import TeleoperationStateError
from backend.shared.control.coordination import gesture_running, motion_start_lock
from backend.shared.control.schemas import (
    ArmActionRequest,
    ControlRequest,
    GripperRequest,
    ManualArmRequest,
)
from backend.shared.control.service import (
    RobotControlBusyError,
    RobotControlError,
    RobotControlService,
    RobotControlStateError,
)

router = APIRouter()


@router.get("/api/robot/control/status")
def robot_control_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_control(request).status()


@router.websocket("/api/robot/control/status/ws")
async def robot_control_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    control: RobotControlService = websocket.app.state.robot_control
    try:
        while True:
            await websocket.send_json(control.status())
            await asyncio.sleep(0.5)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.get("/api/robot/mode")
def robot_mode(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_control(request).mode()
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.websocket("/api/robot/mode/ws")
async def robot_mode_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    control: RobotControlService = websocket.app.state.robot_control
    try:
        while True:
            try:
                payload = await run_in_threadpool(control.mode)
                payload["error"] = None
            except RobotControlBusyError as error:
                payload = {"error": str(error), "control_busy": True}
            except RobotControlError as error:
                payload = {"error": str(error), "control_busy": False}
            await websocket.send_json(payload)
            await asyncio.sleep(1.0)
    except (WebSocketDisconnect, RuntimeError):
        return


@router.get("/api/robot/arm-actions")
def get_arm_actions(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_control(request).available_arm_actions()
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.get("/api/robot/manual-arm/settings")
def manual_arm_settings():
    from backend.shared.control.manual_arm import (
        DEFAULT_SPEED,
        JOINT_LIMITS,
        MAX_SPEED,
        MIN_SPEED,
    )

    return {"joint_limits_rad": JOINT_LIMITS, "min_speed_deg_s": MIN_SPEED,
            "max_speed_deg_s": MAX_SPEED, "default_speed_deg_s": DEFAULT_SPEED}


@router.post("/api/robot/manual-arm")
def manual_arm(request: Request, payload: ManualArmRequest):
    try:
        if payload.action == "heartbeat":
            return robot_control(request).manual_arm("heartbeat")
        with motion_start_lock(request):
            if payload.action in {"apply", "speed"}:
                if (gesture_running(request)
                    or robot_teleoperation(request).status().get("running")
                    or request.app.state.robot_auto_walk.status().get("running")):
                    raise RobotControlBusyError("Stop other motion controllers first.")
            return robot_control(request).manual_arm(payload.action, payload.joints, payload.speed_deg_s)
    except (RobotControlBusyError, RobotControlStateError) as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/gripper")
def gripper_command(request: Request, payload: GripperRequest):
    teleoperation = robot_teleoperation(request)
    try:
        if teleoperation.status().get("running"):
            # Teleoperation owns the serial bus; a second writer corrupts its packets.
            # Send the command through it instead: it holds until the Quest trigger moves.
            return teleoperation.gripper(payload.side, payload.action, payload.opening_percent)
        from backend.shared.control.gripper import command
        return command(payload.action, payload.opening_percent, payload.side)
    except ValueError as error:
        raise HTTPException(status_code=422, detail=str(error)) from error
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except Exception as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/arm-actions/execute")
def execute_arm_action(request: Request, payload: ArmActionRequest) -> _typing38.Dict[str, object]:
    try:
        with motion_start_lock(request):
            if gesture_running(request):
                raise RobotControlBusyError('Stop gesture control before sending an arm action.')
            if robot_teleoperation(request).status().get("running"):
                raise RobotControlBusyError("Stop teleoperation before sending an arm action.")
            if request.app.state.robot_auto_walk.status().get("running"):
                raise RobotControlBusyError("Stop autonomous walking before sending an arm action.")
            return robot_control(request).execute_arm_action(payload.action_id)
    except (RobotControlBusyError, RobotControlStateError) as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/control")
def control_robot(request: Request, payload: ControlRequest) -> _typing38.Dict[str, object]:
    try:
        with motion_start_lock(request):
            if gesture_running(request):
                if payload.action == 'stop':
                    request.app.state.robot_gesture.stop()
                    return dict(robot_control(request).status(), stop_requested=True)
                raise RobotControlBusyError('Stop gesture control before sending another robot command.')
            return robot_control(request).execute(
                payload.action,
                arm=payload.arm,
                speed_deg_s=payload.speed_deg_s,
                hold_seconds=payload.hold_seconds,
            )
    except (RobotControlBusyError, RobotControlStateError) as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error

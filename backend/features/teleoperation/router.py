from __future__ import annotations

import typing as _typing38

from fastapi import APIRouter, HTTPException, Request

from backend.core.dependencies import (
    robot_auto_walk,
    robot_control,
    robot_teleoperation,
)
from backend.core.errors import TeleoperationError, TeleoperationStateError
from backend.features.teleoperation.schemas import TeleoperationStartRequest
from backend.features.teleoperation.xr_process import (
    TeleoperationRequestError,
    validate_xr_cameras,
)
from backend.shared.control.coordination import (
    gesture_running,
    motion_start_lock,
    navigation_running,
)
from backend.shared.control.service import (
    RobotControlBusyError,
    RobotControlError,
    RobotControlService,
)

router = APIRouter()


@router.get("/api/robot/teleoperation/status")
def teleoperation_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_teleoperation(request).status()


@router.post("/api/robot/teleoperation/start")
def start_teleoperation(
    request: Request, payload: TeleoperationStartRequest
) -> _typing38.Dict[str, object]:
    try:
        validate_xr_cameras(payload.cameras)
        with motion_start_lock(request):
            if gesture_running(request) or robot_auto_walk(request).status()['running'] or navigation_running(request):
                raise TeleoperationStateError('Stop gesture control, navigation and autonomous walking before teleoperation.')
            mode = robot_control(request).mode()
            if mode.get("fsm_id") != 811:
                raise TeleoperationStateError(
                    "Teleoperation can only launch when the robot is in locomotion mode 811; "
                    f"current mode is {mode.get('display', 'unknown')}."
                )
            return robot_teleoperation(request).start(payload.input_mode, payload.cameras)
    except TeleoperationRequestError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except TeleoperationError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/teleoperation/tracking/start")
def begin_teleoperation_tracking(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_teleoperation(request).begin_tracking()
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except TeleoperationError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.post("/api/robot/teleoperation/stop")
def stop_teleoperation(request: Request) -> _typing38.Dict[str, object]:
    try:
        result = robot_teleoperation(request).stop()
        control = robot_control(request)
        teleop_interface = (result.get("config") or {}).get("network_interface")
        if not control.network_interface and teleop_interface:
            # Use the teleoperation launcher's robot interface for the
            # post-teleop FSM transition when the backend was launched
            # without UNITREE_NETWORK_INTERFACE.
            control = RobotControlService(network_interface=teleop_interface)
        mode = control.execute("teleoperation_stop")
        return {**result, "robot_mode": mode.get("last_fsm_id")}
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except TeleoperationError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error

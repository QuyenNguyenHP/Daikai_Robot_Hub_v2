from __future__ import annotations

from starlette.concurrency import run_in_threadpool

import typing as _typing38
import asyncio
import os
import threading
from contextlib import asynccontextmanager, contextmanager
from typing import List, Literal

from fastapi import (
    FastAPI,
    HTTPException,
    Request,
    WebSocket,
    WebSocketDisconnect,
)
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, Field
from starlette.concurrency import run_in_threadpool
from starlette.datastructures import UploadFile
from starlette.exceptions import HTTPException as StarletteHTTPException

from backend.face_enrollment import (
    FaceEnrollmentService, FaceEnrollmentError, MAX_FILES, MAX_IMAGE_BYTES, MAX_UPLOAD_BYTES,
)

from backend.robot_development import DevelopmentService

from backend.robot_battery import RobotBatteryService
from backend.gripper_camera import router as gripper_camera_router
from backend.robot_imu import RobotIMUService
from backend.robot_control import (
    RobotControlBusyError,
    RobotControlError,
    RobotControlService,
    RobotControlStateError,
)
from backend.robot_audio import (
    MAX_TEXT_LENGTH,
    RobotAudioBusyError,
    RobotAudioError,
    RobotAudioService,
)
from backend.robot_services import (
    RobotServiceBusyError,
    RobotServiceError,
    RobotServiceManager,
    RobotServiceProtectedError,
)
from backend.robot_teleoperation import (
    RobotTeleoperationService,
    TeleoperationError,
    TeleoperationRequestError,
    TeleoperationStateError,
    validate_xr_cameras,
)
from backend.video_streaming import (
    VideoStreamingError,
    VideoStreamingService,
    VideoStreamingStateError,
)
from backend.voice_ai import VoiceAIClient, VoiceAIError


from backend.robot_stereo_detection import (
    RobotStereoDetectionService, RobotStereoError, RobotStereoStateError,
)
from backend.robot_auto_walk import RobotAutoWalkError, RobotAutoWalkService
from backend.ros2_camera import Ros2CameraService, Ros2CameraError
from backend.robot_gesture import RobotGestureService, GestureControlError
from backend.ros2_lidar import Ros2LidarService, Ros2LidarError
from backend.robot_navigation import RobotNavigationService, NavigationError


@asynccontextmanager
async def lifespan(app: FastAPI):
    # Development verifies firmware through its own read-only client. Console
    # polling must not turn a handover check into a stale/busy observation.
    app.state.robot_development = DevelopmentService()
    app.state.robot_battery = RobotBatteryService()
    app.state.robot_imu = RobotIMUService()
    app.state.robot_control = RobotControlService()
    app.state.robot_audio = RobotAudioService()
    app.state.face_enrollment = FaceEnrollmentService()
    app.state.voice_ai = VoiceAIClient()
    app.state.robot_services = RobotServiceManager()
    app.state.camera_start_lock = threading.Lock()
    app.state.motion_start_lock = threading.Lock()
    app.state.video_streaming = VideoStreamingService()
    app.state.ros2_camera = Ros2CameraService()
    # Teleoperation reads the D415 colour stream from the ROS2 bridge.
    app.state.robot_teleoperation = RobotTeleoperationService(ros2_camera=app.state.ros2_camera)
    app.state.robot_stereo_detection = RobotStereoDetectionService(ros_camera=app.state.ros2_camera)
    app.state.robot_gesture = RobotGestureService(app.state.ros2_camera, app.state.robot_control)
    app.state.robot_auto_walk = RobotAutoWalkService(
        app.state.robot_stereo_detection,
        app.state.robot_control,
    )
    app.state.ros2_lidar = Ros2LidarService()
    # The lidar gate limits autonomous streams only (Auto Walk, Hand Control,
    # Navigation); Console and Teleoperation commands do not use stream_velocity.
    app.state.robot_control.autonomous_gate = app.state.ros2_lidar.autonomous_gate
    app.state.robot_navigation = RobotNavigationService(app.state.ros2_lidar, app.state.robot_control,
                                                        imu=app.state.robot_imu.status)
    app.state.robot_battery.start()
    app.state.robot_imu.start()
    try:
        yield
    finally:
        await run_in_threadpool(app.state.robot_navigation.shutdown)
        await run_in_threadpool(app.state.robot_gesture.shutdown)
        await run_in_threadpool(app.state.robot_auto_walk.shutdown)
        try:
            await run_in_threadpool(app.state.robot_development.shutdown)
        except Exception as exc:
            import logging
            logging.getLogger(__name__).error("Development controller handover failed: %s", exc)
        app.state.robot_battery.stop()
        app.state.robot_imu.stop()
        app.state.robot_control.stop()
        app.state.robot_audio.stop()
        app.state.robot_teleoperation.shutdown()
        app.state.video_streaming.shutdown()
        app.state.robot_stereo_detection.stop()
        # Stop the camera worker before removing its ROS2 IPC directory.
        worker = app.state.robot_stereo_detection._thread
        if worker is not None:
            await run_in_threadpool(worker.join, 5.0)
        await run_in_threadpool(app.state.ros2_camera.shutdown)
        await run_in_threadpool(app.state.ros2_lidar.shutdown)


app = FastAPI(
    title="Daikai Robot Hub API",
    version="1.0.0",
    description="Robot control and monitoring API for the React web application.",
    lifespan=lifespan,
)
app.include_router(gripper_camera_router)

origins = [
    value.strip()
    for value in os.getenv(
        "FR_CORS_ORIGINS", "http://localhost:5173,http://127.0.0.1:5173"
    ).split(",")
    if value.strip()
]
app.add_middleware(
    CORSMiddleware,
    allow_origins=origins,
    allow_credentials=True,
    allow_methods=["GET", "POST", "OPTIONS"],
    allow_headers=["*"],
)


def robot_audio(request: Request) -> RobotAudioService:
    return request.app.state.robot_audio


def voice_ai(request: Request) -> VoiceAIClient:
    return request.app.state.voice_ai


def robot_battery(request: Request) -> RobotBatteryService:
    return request.app.state.robot_battery


def robot_control(request: Request) -> RobotControlService:
    return request.app.state.robot_control


def robot_services(request: Request) -> RobotServiceManager:
    return request.app.state.robot_services


def robot_teleoperation(request: Request) -> RobotTeleoperationService:
    return request.app.state.robot_teleoperation


def gesture_running(request):
    service = getattr(request.app.state, 'robot_gesture', None)
    return service is not None and service.status()['running']


def navigation_running(request):
    service = getattr(request.app.state, 'robot_navigation', None)
    return service is not None and service.status()['running']


@contextmanager
def motion_start_lock(request):
    lock = getattr(request.app.state, 'motion_start_lock', None)
    if lock is None:
        yield
        return
    if not lock.acquire(blocking=False):
        raise HTTPException(status_code=409, detail='Another robot control request is running.')
    try:
        yield
    finally:
        lock.release()


def video_streaming(request: Request) -> VideoStreamingService:
    return request.app.state.video_streaming


class SpeechRequest(BaseModel):
    text: str = Field(min_length=1, max_length=MAX_TEXT_LENGTH)
    speaker_id: _typing38.Optional[int] = Field(default=None, ge=0, le=4)
    volume: _typing38.Optional[int] = Field(default=None, ge=0, le=100)


class ChatMessage(BaseModel):
    role: Literal["user", "assistant"]
    content: str = Field(min_length=1, max_length=10_000)


class RobotTextChatRequest(BaseModel):
    messages: List[ChatMessage] = Field(min_items=1, max_items=30)


class LedRequest(BaseModel):
    red: int = Field(ge=0, le=255)
    green: int = Field(ge=0, le=255)
    blue: int = Field(ge=0, le=255)
    keep_on: bool = False


class ControlRequest(BaseModel):
    action: Literal[
        "stance",
        "zero_torque",
        "enable",
        "disable",
        "forward",
        "backward",
        "left",
        "right",
        "turn_left",
        "turn_right",
        "stop",
        "lie_to_stand",
        "stand_to_lie",
        "crankshaft_start",
        "crankshaft_stop",
        "teleoperation_stop",
    ]
    arm: Literal["left", "right", "both"] = "right"
    speed_deg_s: float = Field(default=120.0, ge=100.0, le=150.0)
    hold_seconds: float = Field(default=0.05, ge=0.05, le=0.5)


class ServiceSwitchRequest(BaseModel):
    name: str = Field(min_length=1, max_length=200)
    enabled: bool


class TeleoperationStartRequest(BaseModel):
    input_mode: Literal["controller"] = "controller"
    # Quest view: [] disables video. None defaults to D415 + gripper.
    cameras: _typing38.Optional[_typing38.List[str]] = None


@app.get("/api/health")
def health(request: Request) -> _typing38.Dict[str, object]:
    return {
        "status": "ok",
        "robot_battery": robot_battery(request).status(),
        "robot_control": robot_control(request).status(),
        "robot_audio": robot_audio(request).status(),
    }


@app.get("/api/robot/battery")
def robot_battery_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_battery(request).status()


@app.websocket("/api/robot/battery/ws")
async def robot_battery_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    battery: RobotBatteryService = websocket.app.state.robot_battery
    try:
        while True:
            await websocket.send_json(battery.status())
            await asyncio.sleep(1.0)
    except (WebSocketDisconnect, RuntimeError):
        return


@app.get("/api/robot/imu")
def robot_imu_status(request: Request) -> _typing38.Dict[str, object]:
    return request.app.state.robot_imu.status()


@app.websocket("/api/robot/imu/ws")
async def robot_imu_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(websocket.app.state.robot_imu.status())
            await asyncio.sleep(0.2)
    except (WebSocketDisconnect, RuntimeError):
        return


@app.get("/api/robot/control/status")
def robot_control_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_control(request).status()


@app.websocket("/api/robot/control/status/ws")
async def robot_control_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    control: RobotControlService = websocket.app.state.robot_control
    try:
        while True:
            await websocket.send_json(control.status())
            await asyncio.sleep(0.5)
    except (WebSocketDisconnect, RuntimeError):
        return


@app.get("/api/video-stream/status")
def video_stream_status(request: Request) -> _typing38.Dict[str, object]:
    return video_streaming(request).status()


@app.post("/api/video-stream/start")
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


@app.get("/api/video-stream/feed")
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


@app.post("/api/video-stream/stop")
def stop_video_stream(request: Request) -> _typing38.Dict[str, object]:
    try:
        return video_streaming(request).stop()
    except VideoStreamingStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VideoStreamingError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.get("/api/robot/services")
def list_robot_services(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_services(request).list()
    except RobotServiceBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotServiceError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.post("/api/robot/services/switch")
def switch_robot_service(
    request: Request,
    payload: ServiceSwitchRequest,
) -> _typing38.Dict[str, object]:
    try:
        return robot_services(request).switch(payload.name, payload.enabled)
    except (RobotServiceBusyError, RobotServiceProtectedError) as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotServiceError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.get("/api/robot/teleoperation/status")
def teleoperation_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_teleoperation(request).status()


@app.post("/api/robot/teleoperation/start")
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


@app.post("/api/robot/teleoperation/tracking/start")
def begin_teleoperation_tracking(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_teleoperation(request).begin_tracking()
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except TeleoperationError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.post("/api/robot/teleoperation/stop")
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


@app.get("/api/robot/mode")
def robot_mode(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_control(request).mode()
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.websocket("/api/robot/mode/ws")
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


class ArmActionRequest(BaseModel):
    action_id: int = Field(ge=0)


@app.get("/api/robot/arm-actions")
def get_arm_actions(request: Request) -> _typing38.Dict[str, object]:
    try:
        return robot_control(request).available_arm_actions()
    except RobotControlBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotControlError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


class ManualArmRequest(BaseModel):
    action: Literal["apply", "heartbeat", "stop", "speed"]
    joints: _typing38.Dict[str, float] = Field(default_factory=dict)
    speed_deg_s: _typing38.Optional[float] = None


@app.get("/api/robot/manual-arm/settings")
def manual_arm_settings():
    from backend.robot_manual_arm import DEFAULT_SPEED, JOINT_LIMITS, MAX_SPEED, MIN_SPEED

    return {"joint_limits_rad": JOINT_LIMITS, "min_speed_deg_s": MIN_SPEED,
            "max_speed_deg_s": MAX_SPEED, "default_speed_deg_s": DEFAULT_SPEED}


@app.post("/api/robot/manual-arm")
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


class GripperRequest(BaseModel):
    action: Literal["open", "close", "status", "set"]
    side: Literal["left", "right"] = "right"
    # Per-side cap (right 50%, left 100%) is checked in backend.robot_gripper.
    opening_percent: _typing38.Optional[float] = Field(default=None, ge=0, le=100, allow_inf_nan=False)


@app.post("/api/robot/gripper")
def gripper_command(request: Request, payload: GripperRequest):
    teleoperation = robot_teleoperation(request)
    try:
        if teleoperation.status().get("running"):
            # Teleoperation owns the serial bus; a second writer corrupts its packets.
            # Send the command through it instead: it holds until the Quest trigger moves.
            return teleoperation.gripper(payload.side, payload.action, payload.opening_percent)
        from backend.robot_gripper import command
        return command(payload.action, payload.opening_percent, payload.side)
    except ValueError as error:
        raise HTTPException(status_code=422, detail=str(error)) from error
    except TeleoperationStateError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except Exception as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.post("/api/robot/arm-actions/execute")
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


@app.post("/api/robot/control")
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


@app.get("/api/robot/speech/status")
def robot_speech_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_audio(request).status()


@app.post("/api/robot/speak")
def speak_on_robot(request: Request, payload: SpeechRequest) -> _typing38.Dict[str, object]:
    try:
        return robot_audio(request).speak(payload.text, speaker_id=payload.speaker_id, volume=payload.volume)
    except RobotAudioBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotAudioError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.get("/api/vision/people")
def enrolled_people(request: Request) -> _typing38.Dict[str, object]:
    try:
        return request.app.state.face_enrollment.people()
    except Exception as error:
        raise HTTPException(status_code=503, detail=f"Could not load the face database: {error}") from error


@app.post("/api/vision/enroll")
async def enroll_face(request: Request) -> _typing38.Dict[str, object]:
    # Bound the multipart body, including chunked uploads, before parsing it.
    received = 0

    async def limited_receive():
        nonlocal received
        message = await request.receive()
        received += len(message.get("body", b""))
        if received > MAX_UPLOAD_BYTES + 256 * 1024:
            raise HTTPException(status_code=413, detail="The total photo upload must be at most 25 MB.")
        return message

    bounded = Request(request.scope, receive=limited_receive)
    try:
        async with bounded.form(max_files=MAX_FILES, max_fields=1) as form:
            raw_name = form.get("name")
            if not isinstance(raw_name, str):
                raise FaceEnrollmentError("Enter a name for this person.")
            name = FaceEnrollmentService.normalize_name(raw_name)
            files = form.getlist("images")
            if not files or len(files) > MAX_FILES or any(not isinstance(file, UploadFile) for file in files):
                raise FaceEnrollmentError("Choose 1–10 photos to register.")
            images = []
            total = 0
            for file in files:
                if file.content_type not in {"image/jpeg", "image/png", "image/webp"}:
                    raise FaceEnrollmentError("Use JPG, PNG or WebP photos.")
                payload = await file.read(MAX_IMAGE_BYTES + 1)
                if len(payload) > MAX_IMAGE_BYTES:
                    raise HTTPException(status_code=413, detail=f"Photo {file.filename} exceeds 5 MB.")
                total += len(payload)
                if total > MAX_UPLOAD_BYTES:
                    raise HTTPException(status_code=413, detail="The total photo upload must be at most 25 MB.")
                images.append((file.filename or "photo", payload))
        return await run_in_threadpool(request.app.state.face_enrollment.enroll, name, images)
    except FaceEnrollmentError as error:
        raise HTTPException(status_code=422, detail=str(error)) from error
    except StarletteHTTPException:
        raise
    except Exception as error:
        raise HTTPException(status_code=503, detail=f"Face registration unavailable: {error}") from error


@app.get("/api/robot/voice-chat/status")
def robot_voice_chat_status(request: Request) -> _typing38.Dict[str, object]:
    return voice_ai(request).status()


@app.post("/api/robot/text-chat")
async def robot_text_chat(
    request: Request,
    payload: RobotTextChatRequest,
) -> _typing38.Dict[str, object]:
    if payload.messages[-1].role != "user":
        raise HTTPException(
            status_code=422,
            detail="The last chat message must be from the user.",
        )

    ai_client = voice_ai(request)
    audio_service = robot_audio(request)
    messages = [message.dict() for message in payload.messages]

    def chat_and_speak() -> _typing38.Dict[str, object]:
        answer = ai_client.chat(messages)
        playback = audio_service.speak_english(answer)
        return {"text": answer, **playback}

    try:
        return await run_in_threadpool(chat_and_speak)
    except RobotAudioBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VoiceAIError as error:
        raise HTTPException(status_code=502, detail=str(error)) from error
    except RobotAudioError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.post("/api/robot/voice-chat")
async def robot_voice_chat(request: Request) -> _typing38.Dict[str, object]:
    content_type = request.headers.get("content-type", "application/octet-stream")
    session_id = request.headers.get("x-voice-session", "robot-console").strip()
    if not session_id or len(session_id) > 100:
        raise HTTPException(status_code=422, detail="Invalid voice session ID.")
    audio = await request.body()
    if not audio or len(audio) > 25 * 1024 * 1024:
        raise HTTPException(
            status_code=413,
            detail="Recorded audio is empty or exceeds 25 MB.",
        )
    ai_client = voice_ai(request)
    audio_service = robot_audio(request)

    def converse_and_play() -> _typing38.Dict[str, object]:
        result = ai_client.converse(audio, content_type, session_id)
        playback = audio_service.play_wav(result.pop("wav"))
        return {**result, **playback}

    try:
        return await run_in_threadpool(converse_and_play)
    except RobotAudioBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except VoiceAIError as error:
        raise HTTPException(status_code=502, detail=str(error)) from error
    except RobotAudioError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@app.post("/api/robot/led")
def set_robot_led(request: Request, payload: LedRequest) -> _typing38.Dict[str, object]:
    try:
        return robot_audio(request).set_led(
            payload.red,
            payload.green,
            payload.blue,
            payload.keep_on,
        )
    except RobotAudioBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotAudioError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


def robot_stereo_detection(request: Request) -> RobotStereoDetectionService:
    return request.app.state.robot_stereo_detection


class Ros2StartRequest(BaseModel):
    external_camera: bool = False
    profile: Literal['rgb_depth', 'rgb_depth_30', 'hand_rgb'] = 'rgb_depth'


class GestureStartRequest(BaseModel):
    dry_run: bool = True
    linear_speed: float = Field(default=0.2, gt=0, le=0.5)
    turn_speed: float = Field(default=0.4, gt=0, le=0.8)


class GestureHeartbeatRequest(BaseModel):
    lease_token: str = Field(min_length=16, max_length=100)


def ros2_status(request):
    return dict(request.app.state.ros2_camera.status(),
                motion=request.app.state.robot_gesture.status(),
                gesture=request.app.state.ros2_camera.gesture())


@app.get('/api/robot/ros2/status')
def get_ros2_status(request: Request):
    return ros2_status(request)


@app.websocket('/api/robot/ros2/ws')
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


@app.post('/api/robot/ros2/start')
def start_ros2_camera(request: Request, payload: Ros2StartRequest):
    try:
        with request.app.state.camera_start_lock:
            request.app.state.ros2_camera.start(external=payload.external_camera, profile=payload.profile)
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


@app.post('/api/robot/ros2/stop')
def stop_ros2_camera(request: Request):
    try:
        with request.app.state.camera_start_lock:
            if gesture_running(request):
                raise Ros2CameraError('Stop gesture control first.')
            request.app.state.ros2_camera.stop()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.post('/api/robot/ros2/gesture/start')
def start_ros2_gesture(request: Request):
    try:
        with request.app.state.camera_start_lock:
            request.app.state.ros2_camera.start_gesture()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.post('/api/robot/ros2/gesture/stop')
def stop_ros2_gesture(request: Request):
    try:
        with motion_start_lock(request), request.app.state.camera_start_lock:
            request.app.state.ros2_camera.stop_gesture()
        return ros2_status(request)
    except Ros2CameraError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.get('/api/robot/ros2/gesture/feed')
def ros2_gesture_feed(request: Request):
    if not request.app.state.ros2_camera.status()['gesture_running']:
        raise HTTPException(status_code=409, detail='Start hand recognition first.')
    return StreamingResponse(request.app.state.ros2_camera.gesture_stream(),
                             media_type='multipart/x-mixed-replace; boundary=frame',
                             headers={'Cache-Control': 'no-store'})


@app.post('/api/robot/gesture-control/start')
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


@app.post('/api/robot/gesture-control/heartbeat')
def gesture_control_heartbeat(request: Request, payload: GestureHeartbeatRequest):
    try:
        return request.app.state.robot_gesture.heartbeat(payload.lease_token)
    except GestureControlError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


class HandControlRequest(BaseModel):
    linear_speed: float = Field(default=0.4, gt=0, le=0.5)
    turn_speed: float = Field(default=0.4, gt=0, le=0.8)


@app.post('/api/robot/hand-control/enable')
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


@app.post('/api/robot/gesture-control/stop')
async def stop_gesture_control(request: Request):
    return request.app.state.robot_gesture.stop()


class CameraSourceRequest(BaseModel):
    source: Literal["stereo", "d415"]


@app.post("/api/robot/stereo/camera-source")
def set_robot_camera_source(request: Request, payload: CameraSourceRequest) -> _typing38.Dict[str, object]:
    try:
        with request.app.state.camera_start_lock:
            if robot_auto_walk(request).status()["running"]:
                raise RobotStereoStateError("Stop autonomous walking before changing camera.")
            detector = robot_stereo_detection(request)
            detector.set_camera_source(payload.source)
            return detector.status()
    except RobotStereoError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


class StereoClassesRequest(BaseModel):
    classes: _typing38.List[str] = Field(min_length=1, max_length=30)


class AutoWalkRequest(BaseModel):
    mode: Literal["avoid", "follow_marker"] = "avoid"
    follow_distance_m: float = Field(default=0.6, ge=0.6, le=3.0)
    forward_steps: int = Field(default=2, ge=1, le=100)
    max_right_turns: int = Field(default=10, ge=1, le=20)
    clearance_m: float = Field(default=0.5, ge=0.3, le=5.0)
    forward_speed_m_s: float = Field(default=0.4, gt=0.0, le=0.5)
    turn_speed_rad_s: float = Field(default=1.0, gt=0.0, le=1.0)


def robot_auto_walk(request: Request) -> RobotAutoWalkService:
    return request.app.state.robot_auto_walk


@app.get("/api/robot/auto-walk/status")
def robot_auto_walk_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_auto_walk(request).status()


@app.websocket("/api/robot/auto-walk/ws")
async def robot_auto_walk_status_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    service: RobotAutoWalkService = websocket.app.state.robot_auto_walk
    try:
        while True:
            await websocket.send_json(service.status())
            await asyncio.sleep(0.2)
    except (WebSocketDisconnect, RuntimeError):
        return


@app.post("/api/robot/auto-walk/start")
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


@app.post("/api/robot/auto-walk/stop")
async def stop_robot_auto_walk(request: Request) -> _typing38.Dict[str, object]:
    return robot_auto_walk(request).stop()


@app.get("/api/robot/stereo/status")
def robot_stereo_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_stereo_detection(request).status()


@app.websocket("/api/robot/stereo/ws")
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


@app.post("/api/robot/stereo/start")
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


@app.post("/api/robot/stereo/start/{view}")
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


@app.post("/api/robot/stereo/stop")
async def stop_robot_stereo(request: Request) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    detector.stop()
    return detector.status()


@app.post("/api/robot/stereo/stop/{view}")
async def stop_robot_stereo_view(
    request: Request,
    view: Literal["detection", "left", "right", "depth"],
) -> _typing38.Dict[str, object]:
    detector = robot_stereo_detection(request)
    detector.stop(view)
    return detector.status()


@app.post("/api/robot/stereo/classes")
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


@app.get("/api/robot/stereo/stream/{view}")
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


class DevelopmentCommand(BaseModel):
    action: Literal["firmware", "r1_control", "stand", "velocity", "one_leg", "sit", "passive", "crouch_walk"]


@app.get("/api/development/status")
async def development_status(request: Request):
    try:
        return await run_in_threadpool(request.app.state.robot_development.status)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc


@app.post("/api/development/control")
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


# --- ROS2 lidar, SLAM and navigation ------------------------------------------

def ros2_lidar(request: Request) -> Ros2LidarService:
    return request.app.state.ros2_lidar


def lidar_payload(state, include_points=False):
    return dict(state.ros2_lidar.status(include_points=include_points),
                motion=state.robot_navigation.status())


class LidarModeRequest(BaseModel):
    mode: Literal['off', 'mapping', 'navigation']
    map_name: _typing38.Optional[str] = Field(default=None, max_length=40)
    initial_x: float = Field(default=0.0, ge=-500, le=500)
    initial_y: float = Field(default=0.0, ge=-500, le=500)
    initial_yaw: float = Field(default=0.0, ge=-7, le=7)
    auto_localize: bool = True


class LidarMapSaveRequest(BaseModel):
    name: str = Field(min_length=1, max_length=40)


class KeepoutZone(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class LidarZonesRequest(BaseModel):
    zones: List[KeepoutZone] = Field(default_factory=list, max_length=50)


class LidarMapSaveAsRequest(BaseModel):
    new_name: str = Field(min_length=1, max_length=40)
    # base64 of the uint8 pixels, row 0 at the top (0 wall, 205 unknown, 254 free)
    pixels: str = Field(min_length=4, max_length=22_000_000)
    zones: _typing38.Optional[List[KeepoutZone]] = Field(default=None, max_length=50)


class LidarGateRequest(BaseModel):
    enabled: _typing38.Optional[bool] = None
    front_stop_m: _typing38.Optional[float] = None
    rear_stop_m: _typing38.Optional[float] = None
    side_stop_m: _typing38.Optional[float] = None
    margin_m: _typing38.Optional[float] = None
    footprint_front_m: _typing38.Optional[float] = None
    footprint_rear_m: _typing38.Optional[float] = None
    footprint_half_width_m: _typing38.Optional[float] = None
    min_points: _typing38.Optional[int] = None
    max_age_s: _typing38.Optional[float] = None


class PoseRequest(BaseModel):
    x: float = Field(ge=-500, le=500)
    y: float = Field(ge=-500, le=500)
    yaw: float = Field(ge=-7, le=7)


class NavigationGoalRequest(PoseRequest):
    max_linear: float = Field(default=0.25, gt=0, le=0.3)
    max_turn: float = Field(default=0.5, gt=0, le=0.6)


class NavigationHeartbeatRequest(BaseModel):
    lease_token: str = Field(min_length=16, max_length=100)


def autonomous_motion_running(request):
    state = request.app.state
    return (navigation_running(request) or gesture_running(request)
            or state.robot_auto_walk.status()['running'])


@app.get('/api/robot/lidar/status')
def get_lidar_status(request: Request):
    return lidar_payload(request.app.state)


@app.websocket('/api/robot/lidar/ws')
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


@app.post('/api/robot/lidar/start')
def start_lidar(request: Request):
    try:
        ros2_lidar(request).start()
        return lidar_payload(request.app.state)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.post('/api/robot/lidar/stop')
def stop_lidar(request: Request):
    # Stopping disarms the gate, so autonomous motion must end first.
    if autonomous_motion_running(request):
        raise HTTPException(status_code=409, detail='Stop navigation, Auto Walk and Hand Control before stopping the lidar.')
    ros2_lidar(request).stop()
    return lidar_payload(request.app.state)


@app.post('/api/robot/lidar/mode')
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


@app.post('/api/robot/lidar/maps/save')
def save_lidar_map(request: Request, payload: LidarMapSaveRequest):
    try:
        return ros2_lidar(request).save_map(payload.name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.get('/api/robot/lidar/maps/{name}')
def get_lidar_map(request: Request, name: str):
    import base64
    try:
        detail = ros2_lidar(request).map_detail(name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    pixels = detail.pop('pixels')
    return dict(detail, pixels=base64.b64encode(pixels.tobytes()).decode('ascii'))


@app.post('/api/robot/lidar/maps/{name}/save-as')
def save_lidar_map_as(request: Request, name: str, payload: LidarMapSaveAsRequest):
    # Map files only: no robot command. The source map is never changed.
    import base64
    import binascii
    import numpy as np
    service = ros2_lidar(request)
    try:
        detail = service.map_detail(name)
        raw = base64.b64decode(payload.pixels, validate=True)
        if len(raw) != detail['width'] * detail['height']:
            raise Ros2LidarError('The edited map has a different size from %s.' % name)
        pixels = np.frombuffer(raw, dtype=np.uint8).reshape(detail['height'], detail['width'])
        zones = None if payload.zones is None else [zone.dict() for zone in payload.zones]
        return service.save_map_as(name, payload.new_name, pixels, zones)
    except (binascii.Error, ValueError) as exc:
        raise HTTPException(status_code=422, detail='Invalid map pixels: %s' % exc) from exc
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.put('/api/robot/lidar/maps/{name}/zones')
def set_lidar_map_zones(request: Request, name: str, payload: LidarZonesRequest):
    try:
        return ros2_lidar(request).set_zones(name, [zone.dict() for zone in payload.zones])
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.delete('/api/robot/lidar/maps/{name}')
def delete_lidar_map(request: Request, name: str):
    try:
        return ros2_lidar(request).delete_map(name)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.get('/api/robot/lidar/map.png')
def lidar_map_png(request: Request):
    from fastapi.responses import FileResponse
    path = ros2_lidar(request).map_png()
    if path is None:
        raise HTTPException(status_code=404, detail='No map yet.')
    return FileResponse(str(path), media_type='image/png', headers={'Cache-Control': 'no-store'})


@app.post('/api/robot/lidar/gate')
def set_lidar_gate(request: Request, payload: LidarGateRequest):
    values = {key: value for key, value in payload.dict().items() if value is not None}
    try:
        return {'settings': ros2_lidar(request).set_gate_settings(values)}
    except Ros2LidarError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@app.post('/api/robot/lidar/initial-pose')
def set_lidar_initial_pose(request: Request, payload: PoseRequest):
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop the navigation session before setting the pose.')
    try:
        ros2_lidar(request).set_initial_pose(payload.x, payload.y, payload.yaw)
        return lidar_payload(request.app.state)
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.post('/api/robot/lidar/auto-localize')
def auto_localize_lidar(request: Request):
    # Localization only: sets amcl's initial pose, never moves the robot.
    if navigation_running(request):
        raise HTTPException(status_code=409, detail='Stop the navigation session before localizing.')
    try:
        result = ros2_lidar(request).auto_localize()
    except Ros2LidarError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return dict(lidar_payload(request.app.state), localization=result)


@app.post('/api/robot/navigation/start')
def start_navigation(request: Request, payload: NavigationGoalRequest):
    try:
        with motion_start_lock(request):
            state = request.app.state
            if gesture_running(request) or state.robot_auto_walk.status()['running'] or state.robot_teleoperation.status()['running']:
                raise NavigationError('Stop Hand Control, Auto Walk and teleoperation before navigation.')
            control = state.robot_control.status()
            if control.get('busy') or control.get('polishing_active'):
                raise NavigationError('Another robot control command is running.')
            switcher = getattr(state.robot_development, 'switcher', None)
            if switcher is not None and (switcher.process is not None or switcher.return_pending):
                raise NavigationError('Return Development control to firmware first.')
            if state.ros2_lidar.localizing():
                raise NavigationError('Wait for localization on the map to finish.')
            # Live FSM, limits and the lidar gate are checked again in stream_velocity.
            return state.robot_navigation.start(payload.x, payload.y, payload.yaw,
                                                max_linear=payload.max_linear, max_turn=payload.max_turn)
    except (NavigationError, Ros2LidarError) as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.post('/api/robot/navigation/heartbeat')
def navigation_heartbeat(request: Request, payload: NavigationHeartbeatRequest):
    try:
        return request.app.state.robot_navigation.heartbeat(payload.lease_token)
    except NavigationError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@app.get('/api/robot/navigation/trace')
def navigation_trace(request: Request):
    # Read-only record of the last navigation session (commands, pose, IMU).
    return request.app.state.robot_navigation.trace()


@app.post('/api/robot/navigation/stop')
async def stop_navigation(request: Request):
    return request.app.state.robot_navigation.stop()


# Optional single-port deployment for the built React UI. Register after APIs.
if os.getenv('R1_SERVE_FRONTEND', '').lower() in {'1', 'true', 'yes'}:
    from pathlib import Path
    from fastapi.staticfiles import StaticFiles
    app.mount('/', StaticFiles(directory=str(Path(__file__).resolve().parents[1] / 'frontend/dist'), html=True), name='frontend')

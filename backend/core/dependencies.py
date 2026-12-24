from __future__ import annotations

from fastapi import Request

from backend.features.console.audio import RobotAudioService
from backend.features.console.voice_ai import VoiceAIClient
from backend.features.robot_navigation.auto_walk import RobotAutoWalkService
from backend.features.system_services.service import RobotServiceManager
from backend.features.teleoperation.service import RobotTeleoperationService
from backend.shared.camera.video_streaming import VideoStreamingService
from backend.shared.control.service import RobotControlService
from backend.shared.telemetry.battery import RobotBatteryService
from backend.shared.vision.stereo_detection import RobotStereoDetectionService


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


def video_streaming(request: Request) -> VideoStreamingService:
    return request.app.state.video_streaming


def robot_stereo_detection(request: Request) -> RobotStereoDetectionService:
    return request.app.state.robot_stereo_detection


def robot_auto_walk(request: Request) -> RobotAutoWalkService:
    return request.app.state.robot_auto_walk

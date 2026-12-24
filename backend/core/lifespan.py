from __future__ import annotations

import threading
from contextlib import asynccontextmanager

from fastapi import FastAPI
from starlette.concurrency import run_in_threadpool

from backend.features.console.audio import RobotAudioService
from backend.features.console.face_enrollment import FaceEnrollmentService
from backend.features.console.voice_ai import VoiceAIClient
from backend.features.development.service import DevelopmentService
from backend.features.lidar_slam.navigation import RobotNavigationService
from backend.features.lidar_slam.service import Ros2LidarService
from backend.features.robot_navigation.auto_walk import RobotAutoWalkService
from backend.features.robot_navigation.gesture import RobotGestureService
from backend.features.system_services.service import RobotServiceManager
from backend.features.teleoperation.service import RobotTeleoperationService
from backend.shared.camera.ros2_camera import Ros2CameraService
from backend.shared.camera.video_streaming import VideoStreamingService
from backend.shared.control.service import RobotControlService
from backend.shared.telemetry.battery import RobotBatteryService
from backend.shared.telemetry.imu import RobotIMUService
from backend.shared.vision.stereo_detection import RobotStereoDetectionService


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

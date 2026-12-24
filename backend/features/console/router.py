from __future__ import annotations

import typing as _typing38

from fastapi import APIRouter, HTTPException, Request
from starlette.concurrency import run_in_threadpool
from starlette.datastructures import UploadFile
from starlette.exceptions import HTTPException as StarletteHTTPException

from backend.core.dependencies import robot_audio, voice_ai
from backend.features.console.audio import RobotAudioBusyError, RobotAudioError
from backend.features.console.face_enrollment import (
    MAX_FILES,
    MAX_IMAGE_BYTES,
    MAX_UPLOAD_BYTES,
    FaceEnrollmentError,
    FaceEnrollmentService,
)
from backend.features.console.schemas import (
    LedRequest,
    RobotTextChatRequest,
    SpeechRequest,
)
from backend.features.console.voice_ai import VoiceAIError

router = APIRouter()


@router.get("/api/robot/speech/status")
def robot_speech_status(request: Request) -> _typing38.Dict[str, object]:
    return robot_audio(request).status()


@router.post("/api/robot/speak")
def speak_on_robot(request: Request, payload: SpeechRequest) -> _typing38.Dict[str, object]:
    try:
        return robot_audio(request).speak(payload.text, speaker_id=payload.speaker_id, volume=payload.volume)
    except RobotAudioBusyError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except RobotAudioError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error


@router.get("/api/vision/people")
def enrolled_people(request: Request) -> _typing38.Dict[str, object]:
    try:
        return request.app.state.face_enrollment.people()
    except Exception as error:
        raise HTTPException(status_code=503, detail=f"Could not load the face database: {error}") from error


@router.post("/api/vision/enroll")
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


@router.get("/api/robot/voice-chat/status")
def robot_voice_chat_status(request: Request) -> _typing38.Dict[str, object]:
    return voice_ai(request).status()


@router.post("/api/robot/text-chat")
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


@router.post("/api/robot/voice-chat")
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


@router.post("/api/robot/led")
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

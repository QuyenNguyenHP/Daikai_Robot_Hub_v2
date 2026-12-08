"""Stream the gripper's UVC camera without decoding or re-encoding frames."""
import asyncio
import os
from pathlib import Path
import shutil
import subprocess

from anyio import CancelScope
from fastapi import APIRouter, HTTPException
from fastapi.responses import StreamingResponse


router = APIRouter()
_viewer_lock = asyncio.Lock()
DEFAULT_DEVICE = "/dev/v4l/by-id/usb-Generic_USB_HD_Camera_200910120001-video-index0"


@router.get("/api/robot/gripper/camera")
async def gripper_camera():
    device = os.getenv("GRIPPER_CAMERA_DEVICE", DEFAULT_DEVICE)
    executable = shutil.which("ffmpeg")
    if not Path(device).is_char_device() or executable is None:
        raise HTTPException(status_code=503, detail="Gripper camera or FFmpeg unavailable.")
    if _viewer_lock.locked():
        raise HTTPException(status_code=409, detail="Gripper camera is already open.")
    return StreamingResponse(
        stream_camera(executable, device),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"},
    )


async def stream_camera(executable, device):
    # A request that raced the preflight check must never open a second capture.
    if _viewer_lock.locked():
        return
    async with _viewer_lock:
        process = None
        try:
            with CancelScope(shield=True):
                process = await asyncio.create_subprocess_exec(
                    executable, "-nostdin", "-hide_banner", "-loglevel", "error",
                    "-f", "v4l2", "-input_format", "mjpeg", "-video_size", "640x360",
                    "-framerate", "30", "-i", device, "-an", "-c:v", "copy",
                    "-flush_packets", "1", "-f", "mpjpeg", "-boundary_tag", "frame", "pipe:1",
                    stdout=subprocess.PIPE,
                )
            while True:
                chunk = await asyncio.wait_for(process.stdout.read(64 * 1024), timeout=5.0)
                if not chunk:
                    break
                yield chunk
        except (OSError, asyncio.TimeoutError):
            return
        finally:
            if process is not None:
                with CancelScope(shield=True):
                    if process.returncode is None:
                        try:
                            process.kill()
                        except ProcessLookupError:
                            pass
                    # Drain piped output so a paused reader cannot delay reaping.
                    await process.communicate()

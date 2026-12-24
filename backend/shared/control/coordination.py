from __future__ import annotations

from contextlib import contextmanager

from fastapi import HTTPException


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

"""ASGI entry point for both Jetson and local development."""
import os

from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

from backend.core.config import configure_app
from backend.core.lifespan import lifespan
from backend.core.paths import PROJECT_ROOT
from backend.core.router import register_routers


def create_app() -> FastAPI:
    app = FastAPI(
        title="Daikai Robot Hub API",
        version="1.0.0",
        description="Robot control and monitoring API for the React web application.",
        lifespan=lifespan,
    )
    configure_app(app)
    register_routers(app)

    # The catch-all frontend mount must follow every API and WebSocket.
    if os.getenv("R1_SERVE_FRONTEND", "").lower() in {"1", "true", "yes"}:
        app.mount("/", StaticFiles(directory=str(PROJECT_ROOT / "frontend/dist"), html=True), name="frontend")
    return app


app = create_app()

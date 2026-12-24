from __future__ import annotations

import typing as _typing38
from typing import List, Literal

from pydantic import BaseModel, Field

from backend.features.console.audio import MAX_TEXT_LENGTH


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

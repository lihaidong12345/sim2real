"""Pydantic DTO（REST/WS 契约，票据 08）。"""
import uuid
from datetime import datetime

from pydantic import BaseModel, Field

from app.models import TaskStatus


class TaskCreate(BaseModel):
    kind: str = Field(min_length=1, max_length=64)
    name: str = Field(min_length=1, max_length=255)
    params: dict = Field(default_factory=dict)
    tokens: list[str] = Field(default_factory=list)
    device_id: uuid.UUID | None = None  # 票据 30：None=按品类自动分配空闲机器人设备


class TaskOut(BaseModel):
    id: uuid.UUID
    kind: str
    name: str
    status: TaskStatus
    progress: float
    params: dict
    resource_tokens: list[str]
    error: str | None
    device_id: uuid.UUID | None = None
    device_name: str | None = None  # API 层 join devices 填充（设备删除后回退 params 快照）
    created_at: datetime | None
    started_at: datetime | None
    finished_at: datetime | None

    model_config = {"from_attributes": True}


class DeviceCreate(BaseModel):
    """票据 30：模拟机器人设备（绑定只发生在机器人设备上，基础设施仍走种子）。"""

    name: str = Field(min_length=1, max_length=255)
    kind: str = Field(pattern="^(drone|quadruped)$")
    model: str = Field(min_length=1, max_length=64, default="x500")


class DeviceUpdate(BaseModel):
    name: str | None = Field(default=None, min_length=1, max_length=255)
    status: str | None = Field(default=None, pattern="^(online|offline)$")


class EventOut(BaseModel):
    seq: int
    task_id: str | None
    type: str
    payload: dict
    created_at: str | None = None


class ArtifactOut(BaseModel):
    id: int
    kind: str
    path: str
    meta: dict
    created_at: datetime | None

    model_config = {"from_attributes": True}

"""Agent 域 schema（票据 18）。"""
from pydantic import BaseModel, Field


class SessionCreate(BaseModel):
    title: str | None = Field(default=None, max_length=255)


class MessageIn(BaseModel):
    text: str = Field(min_length=1, max_length=4000)
    image_b64: str | None = None  # data URL 或裸 base64（多模态⑤）


class ConfirmIn(BaseModel):
    confirm_id: str = Field(min_length=4, max_length=32)
    approved: bool


class AnnotationIn(BaseModel):
    scene_id: str
    image_b64: str = Field(min_length=32)


class AnnotationApplyIn(BaseModel):
    scene_id: str
    annotation: dict


class MaterialIn(BaseModel):
    image_b64: str = Field(min_length=32)


class MaterialApplyIn(BaseModel):
    scene_id: str
    bindings: list[dict] = Field(min_length=1, max_length=20)

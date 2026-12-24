"""视觉诊断域 schema（票据 26 / P1⑥）。"""
from pydantic import BaseModel, Field


class SceneQualityIn(BaseModel):
    scene_id: str
    image_b64: str = Field(min_length=32)


class QualityApplyIn(BaseModel):
    scene_id: str
    report: dict


class TrainingDiagnosisIn(BaseModel):
    task_id: str | None = None  # Replica 演示航线等无任务态也允许发图诊断
    image_b64: str = Field(min_length=32)
    hud: dict = Field(default_factory=dict)


class ChartInterpretIn(BaseModel):
    title: str = Field(default="图表", max_length=120)
    data: dict | list = Field(default_factory=dict)
    image_b64: str = Field(min_length=32)

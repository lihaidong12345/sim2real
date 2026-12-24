"""数据回流域模型：backflow_items 血缘登记表（票 115；票 101 §定案「最小后端硬前提」）。

一张表承载三条来源的血缘：multipart 上传（upload）、运行时回流（runtime，票 115 §7：
网关日志/执行产物与 multipart 文件同一张表）、优化派生物（derive，parent 指向输入行）。
导入物 → 优化产物 → 去向（scene/dataset/defect/metrics）沿 parent_id 链 + dest 字段可追溯。
"""
import uuid
from datetime import datetime

from sqlalchemy import BigInteger, DateTime, ForeignKey, String, Text, func
from sqlalchemy.dialects.postgresql import JSONB, UUID
from sqlalchemy.orm import Mapped, mapped_column

from app.core.db import Base


class BackflowItem(Base):
    __tablename__ = "backflow_items"

    id: Mapped[uuid.UUID] = mapped_column(UUID(as_uuid=True), primary_key=True, server_default=func.gen_random_uuid())
    # 血缘父项（压缩包解压出的子文件 / 指标派生物 / 运行时登记的任务产物）；根项为 NULL
    parent_id: Mapped[uuid.UUID | None] = mapped_column(
        ForeignKey("backflow_items.id", ondelete="CASCADE"), nullable=True, index=True
    )
    source: Mapped[str] = mapped_column(String(16))  # upload / runtime / derive
    kind: Mapped[str] = mapped_column(String(32), index=True)
    # photo / video / mesh / pointcloud / dataset_colmap / dataset_yolo / label /
    # ulog / log_bag / telemetry / archive / usd / hdf5 / unknown / metrics
    level: Mapped[str] = mapped_column(String(4))  # L0 仅索引 / L1 自动优化 / L2 需确认
    status: Mapped[str] = mapped_column(String(16), index=True)
    # staged(已落盘待导入) / indexed(L0 登记) / imported(优化链完成或已派发) /
    # partial(链路部分完成) / failed / pending_review(L2 待人工) / rejected / accepted
    path: Mapped[str] = mapped_column(Text)  # 相对项目根（\ 统一为 /）
    sha256: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    size: Mapped[int] = mapped_column(BigInteger, default=0)
    sniffed_type: Mapped[str | None] = mapped_column(String(64), nullable=True)
    # 重链路（COLMAP 重建 / YOLO 微调 / 场景入库）的编排任务回指
    task_id: Mapped[uuid.UUID | None] = mapped_column(
        ForeignKey("tasks.id", ondelete="SET NULL"), nullable=True
    )
    dest: Mapped[str | None] = mapped_column(String(16), nullable=True)
    # scene / dataset / defect / metrics / frames / evidence
    dest_ref: Mapped[str | None] = mapped_column(Text, nullable=True)
    meta: Mapped[dict] = mapped_column(JSONB, default=dict)
    error: Mapped[str | None] = mapped_column(Text, nullable=True)
    created_at: Mapped[datetime] = mapped_column(DateTime(timezone=True), server_default=func.now())

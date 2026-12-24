"""task-device binding (ticket 30: 模拟设备池 + 任务-设备绑定)

Revision ID: a1f2c3d4e5b6
Revises: c437606dcc8e
Create Date: 2026-09-13

"""
from typing import Sequence, Union

import sqlalchemy as sa
from alembic import op
from sqlalchemy.dialects import postgresql

# revision identifiers, used by Alembic.
revision: str = 'a1f2c3d4e5b6'
down_revision: Union[str, None] = 'c437606dcc8e'
branch_labels: Union[str, None] = None
depends_on: Union[str, None] = None


def upgrade() -> None:
    op.add_column(
        'tasks',
        sa.Column('device_id', postgresql.UUID(as_uuid=True), sa.ForeignKey('devices.id', ondelete='SET NULL'), nullable=True),
    )
    op.create_index('ix_tasks_device_id', 'tasks', ['device_id'])


def downgrade() -> None:
    op.drop_index('ix_tasks_device_id', table_name='tasks')
    op.drop_column('tasks', 'device_id')

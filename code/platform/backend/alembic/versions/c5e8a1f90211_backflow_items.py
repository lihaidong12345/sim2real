"""backflow_items 血缘登记表（票 115：数据回流闭环统一入口 + 血缘登记）

Revision ID: c5e8a1f90211
Revises: a1f2c3d4e5b6
Create Date: 2026-10-24

"""
from typing import Sequence, Union

import sqlalchemy as sa
from alembic import op
from sqlalchemy.dialects import postgresql

# revision identifiers, used by Alembic.
revision: str = 'c5e8a1f90211'
down_revision: Union[str, None] = 'a1f2c3d4e5b6'
branch_labels: Union[str, None] = None
depends_on: Union[str, None] = None


def upgrade() -> None:
    op.create_table(
        'backflow_items',
        sa.Column('id', postgresql.UUID(as_uuid=True), server_default=sa.text('gen_random_uuid()'), primary_key=True),
        sa.Column('parent_id', postgresql.UUID(as_uuid=True),
                  sa.ForeignKey('backflow_items.id', ondelete='CASCADE'), nullable=True),
        sa.Column('source', sa.String(16), nullable=False),
        sa.Column('kind', sa.String(32), nullable=False, index=True),
        sa.Column('level', sa.String(4), nullable=False),
        sa.Column('status', sa.String(16), nullable=False, index=True),
        sa.Column('path', sa.Text(), nullable=False),
        sa.Column('sha256', sa.String(64), nullable=True, index=True),
        sa.Column('size', sa.BigInteger(), nullable=False, server_default='0'),
        sa.Column('sniffed_type', sa.String(64), nullable=True),
        sa.Column('task_id', postgresql.UUID(as_uuid=True),
                  sa.ForeignKey('tasks.id', ondelete='SET NULL'), nullable=True),
        sa.Column('dest', sa.String(16), nullable=True),
        sa.Column('dest_ref', sa.Text(), nullable=True),
        sa.Column('meta', postgresql.JSONB(), nullable=True, server_default='{}'),
        sa.Column('error', sa.Text(), nullable=True),
        sa.Column('created_at', sa.DateTime(timezone=True), server_default=sa.func.now(), nullable=False),
    )
    op.create_index('ix_backflow_items_parent_id', 'backflow_items', ['parent_id'])


def downgrade() -> None:
    op.drop_index('ix_backflow_items_parent_id', table_name='backflow_items')
    op.drop_table('backflow_items')

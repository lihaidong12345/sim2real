"""幂等建库引导：PG 独立角色 + 独立库 sim2real（票据 08/11），随后 Alembic 迁移到 head。

用法（backend 目录下，先配好 .env）：
    .venv/Scripts/python scripts/bootstrap_db.py
建测试库（跑 pytest 前执行一次，库名取自环境变量）：
    SIM2REAL_PG_DB=sim2real_test .venv/Scripts/python scripts/bootstrap_db.py
可重复执行：角色/库已存在则校验并跳过，仅同步密码；表结构由 Alembic 幂等升级。
"""
import asyncio
import sys
from pathlib import Path

import asyncpg

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from alembic import command  # noqa: E402
from alembic.config import Config  # noqa: E402

from app.core.config import get_settings  # noqa: E402


def _quote_ident(name: str) -> str:
    return '"' + name.replace('"', '""') + '"'


def _quote_literal(value: str) -> str:
    return "'" + value.replace("'", "''") + "'"


async def ensure_role_and_db() -> None:
    s = get_settings()
    conn = await asyncpg.connect(
        host=s.pg_host, port=s.pg_port, user=s.pg_admin_user,
        password=s.pg_admin_password, database=s.pg_admin_db,
    )
    try:
        role_exists = await conn.fetchval("SELECT 1 FROM pg_roles WHERE rolname = $1", s.pg_user)
        if role_exists:
            await conn.execute(
                f"ALTER ROLE {_quote_ident(s.pg_user)} LOGIN PASSWORD {_quote_literal(s.pg_password)}"
            )
            print(f"[bootstrap] 角色 {s.pg_user} 已存在，密码已同步")
        else:
            await conn.execute(
                f"CREATE ROLE {_quote_ident(s.pg_user)} LOGIN PASSWORD {_quote_literal(s.pg_password)}"
            )
            print(f"[bootstrap] 角色 {s.pg_user} 已创建")

        db_exists = await conn.fetchval("SELECT 1 FROM pg_database WHERE datname = $1", s.pg_db)
        if db_exists:
            print(f"[bootstrap] 数据库 {s.pg_db} 已存在，跳过创建")
        else:
            # CREATE DATABASE 不能在事务块内执行；asyncpg 单语句默认自动提交，可用
            await conn.execute(
                f"CREATE DATABASE {_quote_ident(s.pg_db)} OWNER {_quote_ident(s.pg_user)}"
            )
            print(f"[bootstrap] 数据库 {s.pg_db} 已创建（owner={s.pg_user}）")
    finally:
        await conn.close()


def migrate_to_head() -> None:
    cfg = Config(str(Path(__file__).resolve().parents[1] / "alembic.ini"))
    command.upgrade(cfg, "head")
    print("[bootstrap] Alembic 已升级到 head")


if __name__ == "__main__":
    asyncio.run(ensure_role_and_db())
    migrate_to_head()
    print(f"[bootstrap] 完成：独立库 {get_settings().pg_db} + 独立角色就绪")

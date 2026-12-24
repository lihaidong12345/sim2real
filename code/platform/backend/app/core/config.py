"""平台配置（票据 08：端口 .env 化，SIM2REAL_* 前缀；不做登录，后端只听本机）。"""
import re
from functools import lru_cache
from pathlib import Path

from pydantic_settings import BaseSettings, SettingsConfigDict

from app.core import host, runtime


def win_to_wsl_path(win_path: str) -> str:
    """C:\\Users\\...\\sim2real → /mnt/c/Users/.../sim2real（Windows 开发 → WSL 链路）。

    Linux 宿主上链路与后端同机、同一个文件系统，路径原样返回（必须是绝对路径）。
    """
    if runtime.is_native_linux_host():
        if not win_path.startswith("/"):
            raise ValueError(f"Linux 宿主上链路路径须为绝对路径: {win_path}")
        return win_path
    p = win_path.replace("\\", "/")
    m = re.match(r"^([A-Za-z]):(.*)$", p)
    if not m:
        raise ValueError(f"非 Windows 路径，无法转 WSL: {win_path}")
    return f"/mnt/{m.group(1).lower()}{m.group(2)}"


class Settings(BaseSettings):
    model_config = SettingsConfigDict(
        env_prefix="SIM2REAL_", env_file=".env", env_file_encoding="utf-8", extra="ignore"
    )

    # PG 独立库 sim2real + 独立角色（连接级硬隔离，票据 11）
    pg_host: str = "127.0.0.1"
    pg_port: int = 5433
    pg_db: str = "sim2real"
    pg_user: str = "sim2real_app"
    pg_password: str = "sim2real_dev"
    # 建库引导用的实例管理员账号
    pg_admin_user: str = "demo"
    pg_admin_password: str = ""
    pg_admin_db: str = "postgres"

    api_host: str = "127.0.0.1"
    api_port: int = 8421
    # 接口文档（/docs、/redoc、/openapi.json）。后端没有认证，文档页等于把接口清单交给任何
    # 能连上的人：宿主形态只听本机，默认开；compose 形态在 docker/compose.platform.yml 里关掉
    api_docs_enabled: bool = True

    # WSL 链路 runner（票据 03/08；项目根自动推导，可用 SIM2REAL_WSL_PROJECT_ROOT 覆盖）
    wsl_distro: str = "Ubuntu-24.04"
    wsl_user: str = "dev"
    wsl_project_root: str = ""  # 空 = 由仓库位置自动推导（C:\...\sim2real → /mnt/c/...；Linux 宿主上即仓库本身）

    # Agent GLM（票据 08：Key 在 .env 不入 git；默认档位 = 2026-09 实测可用免费档，
    # 付费旗舰 glm-5 系该账户 429，可经 SIM2REAL_GLM_CHAT_MODEL / _VISION_MODEL 切换）
    glm_api_key: str = ""
    glm_base_url: str = "https://open.bigmodel.cn/api/paas/v4"
    glm_chat_model: str = "glm-4.5-flash"
    glm_vision_model: str = "glm-4v-flash"

    # Real2Sim 重建（票据 20）：COLMAP 4.2 Windows CUDA 版（v1 环境脚本 scripts/win/020-colmap.ps1 装于 tools/）；
    # Linux 宿主上缺省为 tools/bin/colmap（由迁移包放置）
    colmap_bin: str = host.default_colmap_bin()

    # 票110：策略扫描无法从 run 目录/manifest 推断品类时的回退值（quadruped|drone）
    policy_default_device_kind: str = "quadruped"

    @property
    def async_db_url(self) -> str:
        return (
            f"postgresql+asyncpg://{self.pg_user}:{self.pg_password}"
            f"@{self.pg_host}:{self.pg_port}/{self.pg_db}"
        )

    @property
    def project_root_win(self) -> str:
        """仓库根（Windows 侧）：backend/app/core/config.py → 上溯 5 级（core→app→backend→platform→code→根）。"""
        return str(Path(__file__).resolve().parents[5])

    @property
    def project_root_wsl(self) -> str:
        if self.wsl_project_root:
            return self.wsl_project_root
        return win_to_wsl_path(self.project_root_win)


@lru_cache
def get_settings() -> Settings:
    return Settings()

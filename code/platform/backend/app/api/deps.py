"""FastAPI 依赖：从应用状态取单例服务。"""
from app.services.agent import AgentService
from app.services.orchestrator import Orchestrator
from app.services.visual_diagnosis import VisualDiagnosisService


def get_orchestrator() -> Orchestrator:
    from app.main import app_state

    return app_state.orchestrator


def get_agent_service() -> AgentService:
    from app.main import app_state

    return app_state.agent


def get_visual_service() -> VisualDiagnosisService:
    from app.main import app_state

    return app_state.visual

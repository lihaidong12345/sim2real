"""状态机迁移表约束（纯单元，不依赖 DB）。"""
from app.models import TaskStatus
from app.services.orchestrator import TRANSITIONS, IllegalTransition


def test_terminal_states_have_no_outgoing():
    for status in (TaskStatus.done, TaskStatus.failed, TaskStatus.cancelled):
        assert TRANSITIONS[status] == set(), f"{status} 应为终态"


def test_happy_path_transitions():
    assert TaskStatus.running in TRANSITIONS[TaskStatus.queued]
    assert {TaskStatus.done, TaskStatus.failed, TaskStatus.cancelled} <= TRANSITIONS[TaskStatus.running]


def test_queued_cannot_jump_to_done():
    assert TaskStatus.done not in TRANSITIONS[TaskStatus.queued]


def test_paused_can_resume_or_cancel():
    assert {TaskStatus.running, TaskStatus.cancelled} <= TRANSITIONS[TaskStatus.paused]


def test_illegal_transition_error_type():
    # _apply_transition 对非法迁移抛 IllegalTransition（行为在集成测试中覆盖）
    assert issubclass(IllegalTransition, Exception)

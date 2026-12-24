"""测试套件的数据库守卫：夹具在每个用例前 TRUNCATE 任务域表，套件只能连专用的 *_test 库。"""
import os
import subprocess
import sys
from pathlib import Path

_BACKEND_DIR = Path(__file__).resolve().parents[1]

# 子进程按 pytest 的方式先导入 conftest，再问 Settings 连的是哪个库
_PROBE = (
    "import tests.conftest; "
    "from app.core.config import get_settings; "
    "print(get_settings().pg_db)"
)


def test_environment_cannot_point_suite_at_another_database():
    """环境变量把库名指向开发库时，测试进程仍然连专用测试库，不会去清空它。"""
    proc = subprocess.run(
        [sys.executable, "-c", _PROBE],
        cwd=_BACKEND_DIR,
        env={**os.environ, "SIM2REAL_PG_DB": "sim2real"},
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert proc.returncode == 0, proc.stderr[-2000:]
    assert proc.stdout.strip() == "sim2real_test"


def test_suite_refuses_to_start_when_it_would_connect_to_a_non_test_database():
    """守卫看的是套件实际要连的库，不是 conftest 里的常量：强制设置一旦失效（比如有人改回
    setdefault，而环境变量指向开发库），导入 conftest 就直接报错，不会带着错误的库跑起来。
    这里让 get_settings 返回开发库来模拟失效。"""
    probe = (
        "import app.core.config as config; "
        "config.get_settings = lambda: config.Settings(pg_db='sim2real'); "
        "import tests.conftest"
    )
    proc = subprocess.run(
        [sys.executable, "-c", probe],
        cwd=_BACKEND_DIR,
        env={**os.environ, "SIM2REAL_PG_DB": "sim2real"},
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert proc.returncode != 0
    assert "RuntimeError" in proc.stderr and "'sim2real'" in proc.stderr

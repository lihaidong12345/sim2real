"""策略下发（Mock 网关）——REST 与 Agent 工具共用同一实现。

项6 遗留双实现收编（票 99-S3）：`api/policies.deploy_policy` 与
`services/agent_tools.register_deploy` 此前各抄一份，行为一致。

票 120 前仅 DB 登记；票 123 边界修正（2026-10-24）升级狗端策略中心「下发」为真下发：
- 选中策略包（三件套 npz/manifest/runtime，`policy_downlink.load_policy_pkg` 强制一致性）
  → 设备网关 :8420 真字节 deploy（无会话自动拉起、有会话热切换——网关 `deploy()` 下一
  控制步生效，runtime 侧下个任务生效）→ 回执 sha256 对账（`mock_hil_verify.verify_dog_deploy`，
  模拟真机验证段）；
- **active 记账**：下发成功写 `assets/policies/active_deploy.json`（机型 → 版本指针，
  会话启动据此采用 active 版本，跳过按约定名 re-deploy；见 `teleop.start`）。DB 侧
  `meta.deploys` 记录带 `active: true` 供审计，sidecar 为会话接线运行时源（teleop 不查 DB）；
- 下发失败登记照常（记录 `ok: false` + `error`，hil_verify 如实 failed）；策略包缺失/
  机型不可辨 → PolicyPkgError（API 层 422，无可登记物）。

登记记录（追加 `Policy.meta.deploys`，additive 兼容票前 `{gateway, at}` 旧记录）：
`{gateway, at, deploy, policy, robot, ok, ack?, error?, active, hil_verify, note?}`。
"""
import hashlib
import json
import os
import re
import time
import uuid
from pathlib import Path

import httpx
from sqlalchemy.ext.asyncio import AsyncSession

from app.models import Policy


class PolicyNotFound(LookupError):
    """策略 ID 不存在（与 UUID 解析失败区分，避免宽泛 LookupError 误报 404）。"""


async def append_deploy(session: AsyncSession, policy_id: str, gateway: str) -> tuple[Policy, list[dict]]:
    """登记一次下发（追加 `policy.meta.deploys`）；策略不存在 → PolicyNotFound。

    票 123 后仍保留：Agent 工具与「无可执行策略包」占位行（无 checkpoint_path）走此路径。
    """
    policy = await session.get(Policy, uuid.UUID(policy_id))
    if policy is None:
        raise PolicyNotFound("策略不存在")
    meta = dict(policy.meta or {})
    deploys = list(meta.get("deploys", []))
    deploys.append({"gateway": gateway, "at": time.strftime("%Y-%m-%d %H:%M:%S")})
    meta["deploys"] = deploys
    policy.meta = meta
    await session.commit()
    return policy, deploys


# ---------- 票 123：active 记账（会话接线运行时源） ----------


def active_deploy_path() -> Path:
    from app.core.config import get_settings

    return Path(get_settings().project_root_win) / "assets" / "policies" / "active_deploy.json"


def read_active_deploy(robot: str) -> dict | None:
    """读机型 active 策略指针；缺失/损坏/条目残缺 → None（回退约定名口径）。"""
    p = active_deploy_path()
    if not p.is_file():
        return None
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        return None
    entry = data.get(robot) if isinstance(data, dict) else None
    if isinstance(entry, dict) and entry.get("policy") and entry.get("run_dir") and entry.get("deploy"):
        return entry
    return None


def _write_active_deploy(robot: str, entry: dict) -> None:
    p = active_deploy_path()
    p.parent.mkdir(parents=True, exist_ok=True)
    data: dict = {}
    if p.is_file():
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            data = {}
    if not isinstance(data, dict):
        data = {}
    data[robot] = entry
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, p)


def _robot_of(manifest: dict | None, runtime: dict | None, policy_name: str) -> str:
    """机型解析：manifest/runtime.robot（unitree_b2 等）→ 包名 _b2_/_go2_ 线索 → 拒绝。"""
    for doc in (manifest, runtime):
        robot = (doc or {}).get("robot")
        if robot:
            for r in ("b2", "go2"):
                if str(robot).endswith(r):
                    return r
    m = re.search(r"_(b2|go2)_", policy_name)
    if m:
        return m.group(1)
    raise ValueError(
        f"无法确定机型(manifest.robot={(manifest or {}).get('robot')!r}, name={policy_name!r})")


async def deploy_policy_real(session: AsyncSession, policy_id: str,
                             gateway: str = "mock-8420") -> tuple[Policy, dict]:
    """狗端策略中心真下发全编排（票 123）：包装载 → 机型解析 → 网关在线（收养/拉起）→
    deploy_policy_pkg 真字节下发 → sha256 对账 + 模拟真机验证 → meta.deploys 追加 →
    active 记账。返回 (policy, 本次记录)。

    - 无 checkpoint_path / 盘上无 policy.npz（无人机侧占位行等）→ 降级 append_deploy 登记语义；
    - 包侧车不一致/机型不可辨 → PolicyPkgError（宁不下发，不发半包）；
    - 网关不可达/拉起失败 → 记录 ok:false（登记照常），active sidecar 不动。
    """
    from app.services.mock_hil_verify import verify_dog_deploy
    from app.services.policy_downlink import PolicyPkgError, deploy_policy_pkg, load_policy_pkg

    policy = await session.get(Policy, uuid.UUID(policy_id))
    if policy is None:
        raise PolicyNotFound("策略不存在")
    meta = dict(policy.meta or {})
    deploys = list(meta.get("deploys", []))
    record: dict = {"gateway": gateway, "at": time.strftime("%Y-%m-%d %H:%M:%S")}

    ckpt = policy.checkpoint_path
    run_dir = Path(ckpt).parent if ckpt else None
    if run_dir is None or not (run_dir / "policy.npz").is_file():
        record.update({"note": "无可执行策略包（checkpoint/npz 缺失）——仅登记", "ok": False,
                       "active": False})
        deploys.append(record)
        meta["deploys"] = deploys
        policy.meta = meta
        await session.commit()
        return policy, record
    try:
        pkg_obj = load_policy_pkg(run_dir)
        robot = _robot_of(pkg_obj.manifest, pkg_obj.runtime, policy.name)
    except (PolicyPkgError, ValueError) as exc:
        raise PolicyPkgError(str(exc)) from exc

    record.update({"deploy": f"strategy/{pkg_obj.name}", "policy": pkg_obj.name, "robot": robot})
    from app.services.teleop import TeleopError  # 惰性导入（teleop 亦反查本模块，避免 import 环）
    ack = None
    error = None
    try:
        from app.services import teleop as teleop_svc

        await teleop_svc.ensure_dog_gateway(robot)
        async with httpx.AsyncClient(
                timeout=5.0,
                limits=httpx.Limits(max_keepalive_connections=0)) as client:
            ack = await deploy_policy_pkg(client, f"http://127.0.0.1:{teleop_svc.GATEWAY_PORT}",
                                          pkg_obj, deploy_name=record["deploy"])
    except (TeleopError, httpx.HTTPError, ValueError) as exc:
        # TeleopError=网关拉起/占用；HTTPError=下发 HTTP 失败；ValueError=网关回执 JSON 损坏。
        # 不再宽捕 Exception：编程类 bug 不应被吞成「下发失败登记」。
        error = str(exc)
    record["ok"] = ack is not None
    if ack is not None:
        record["ack"] = ack
        record["active"] = True
    else:
        record["error"] = error
        record["active"] = False
    record["hil_verify"] = verify_dog_deploy(
        hashlib.sha256(pkg_obj.npz_bytes).hexdigest(), ack, pkg_consistent=True, error=error)
    deploys.append(record)
    meta["deploys"] = deploys
    policy.meta = meta
    if record["ok"]:
        _write_active_deploy(robot, {"deploy": record["deploy"], "policy": pkg_obj.name,
                                     "run_dir": str(run_dir), "policy_id": str(policy.id),
                                     "at": record["at"]})
    await session.commit()
    return policy, record

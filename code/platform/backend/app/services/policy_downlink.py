"""票 119 狗端策略包下发模块（平台 → 机载计算单元，显式化「下发物」通路）。

通路口径（票 100 契约三分载体 + 票 119「下发通路说明」，协议级）：
- 本模块负责全平台唯一真字节下发段：平台后端 --HTTP/1.1--> 机载计算单元。
  今日由本机 Mock 网关（127.0.0.1:8420，gateway_velocity.py）顶替该载体：
  POST /api/v1/policy/deploy（policy.npz 原始字节）→ POST /api/v1/policy/meta
  （policy_manifest.json + policy_runtime.json 侧车）——三件同版本、同载体。
- 浏览器 → 平台后端 = WebSocket /ws/control + REST（api/teleop.py），不经本模块。
- 机载计算单元 → 机器本体 = Unitree SDK2 DDS rt/lowcmd|rt/lowstate（真机挂账，硬件不做；
  仿真侧等价物 = 网关 env.step 直驱 MuJoCo）。无人机侧无模型文件（mission=MAVLink 直传
  飞控本体；flight_plan/setpoint=OFFBOARD 伴飞计算机），与本模块无关。
"""
import json
from dataclasses import dataclass
from pathlib import Path

import httpx


class PolicyPkgError(RuntimeError):
    """策略包缺失或侧车不一致（拒发——宁可不下发，不发半包）。"""


@dataclass
class PolicyPkg:
    name: str
    npz_bytes: bytes
    manifest: dict | None   # policy_manifest.json；缺失=None（npz-only 旧包）
    runtime: dict | None    # policy_runtime.json；缺失=None（票 119 前旧包）
    run_dir: Path


def _read_json(path: Path) -> dict | None:
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except ValueError as e:
        raise PolicyPkgError(f"侧车 JSON 损坏: {path}({e})") from e


def check_pkg_consistency(manifest: dict, runtime: dict) -> None:
    """manifest ↔ runtime 对齐校验：版本（name）、载体（robot）、控制口径逐项一致。"""
    if manifest.get("robot") != runtime.get("robot"):
        raise PolicyPkgError(
            f"载体不一致: manifest.robot={manifest.get('robot')!r} ≠ runtime.robot={runtime.get('robot')!r}")
    if manifest.get("name") != runtime.get("name"):
        raise PolicyPkgError(
            f"版本不一致: manifest.name={manifest.get('name')!r} ≠ runtime.name={runtime.get('name')!r}")
    control = runtime.get("control") or {}
    for m_key, r_key in (("ctrl_dt", "ctrl_dt_s"), ("act_scale", "act_scale"), ("action_clip", "action_clip")):
        if manifest.get(m_key) != control.get(r_key):
            raise PolicyPkgError(
                f"控制口径不一致: manifest.{m_key}={manifest.get(m_key)!r} ≠ runtime.control.{r_key}={control.get(r_key)!r}")


def load_policy_pkg(run_dir: Path) -> PolicyPkg:
    """读 run 目录三件套。npz 必须在；manifest/runtime 侧车缺失=旧包（npz-only 降级可用）。"""
    npz = run_dir / "policy.npz"
    if not npz.is_file():
        raise PolicyPkgError(f"策略包不存在: {npz}(票22 velocity 训练产物)")
    manifest = _read_json(run_dir / "policy_manifest.json")
    runtime = _read_json(run_dir / "policy_runtime.json")
    if manifest is not None and runtime is not None:
        check_pkg_consistency(manifest, runtime)
    return PolicyPkg(name=run_dir.name, npz_bytes=npz.read_bytes(),
                     manifest=manifest, runtime=runtime, run_dir=run_dir)


async def deploy_policy_pkg(client: httpx.AsyncClient, base_url: str, pkg: PolicyPkg,
                            deploy_name: str | None = None) -> dict:
    """依序下发到机载计算单元（Mock 网关）：npz 字节 → meta 侧车。

    - 旧 npz-only 协议保持可用：侧车缺失只 POST deploy；对端为旧网关（meta 端点 404）时
      容忍降级（npz 已部署成功，对端按内置默认跑），其余错误照抛。
    - 返回 {name, deployed, meta_sent} 供会话状态/日志留痕；票123 补
      `gateway_deploy_sha256`（网关对收到的 npz 字节的摘要回执，旧网关无此键=None，
      供 mock_hil_verify 对账——None 时对账如实 failed，不打假通过）。
    """
    name = deploy_name or f"teleop/{pkg.name}"
    resp = await client.post(f"{base_url}/api/v1/policy/deploy", params={"name": name},
                             content=pkg.npz_bytes)
    resp.raise_for_status()
    gateway_deploy_sha256 = resp.json().get("sha256")  # 票123
    deployed = ["policy.npz"]
    meta_sent = False
    if pkg.manifest is not None or pkg.runtime is not None:
        resp = await client.post(f"{base_url}/api/v1/policy/meta",
                                 json={"name": pkg.name, "manifest": pkg.manifest,
                                       "runtime": pkg.runtime})
        if resp.status_code == 404:  # 旧网关无 meta 端点：npz-only 降级
            return {"name": name, "deployed": deployed, "meta_sent": False,
                    "gateway_deploy_sha256": gateway_deploy_sha256}
        resp.raise_for_status()
        meta_sent = True
        deployed.append("policy/meta")
    return {"name": name, "deployed": deployed, "meta_sent": meta_sent,
            "gateway_deploy_sha256": gateway_deploy_sha256}

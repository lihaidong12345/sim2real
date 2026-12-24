"""票 123 模拟真机验证段（狗/机两链共用）。

口径（票 123 范围 4，map.md 边界拍板 2026-10-24）：最后「真机验证」段以模拟结果替代——
但结论必须由真代码跑完**真实可跑的预检**后给出：包一致性、网关 ack、sha256 对账、
航线可解析。预检全过 → `{stage: "hil_verify", result: "pass", mode: "simulated", ...}`；
任一失败 → 如实 `failed`（不打假通过）。「通过(模拟)」仅是真机 FC/HIL 验收缺位的
替代结论（硬件不做），UI 与 deploys 记录均明示模拟标。

记录即票面契约 shape：`{stage, result, mode, checked: [{check, ok, detail?}], at}`，
整体追加进对应载体（Policy.meta.deploys / waypoints sidecar / SceneAsset.meta.deploys）。
"""
import time


def _check(name: str, ok: bool, detail: str | None = None) -> dict:
    c = {"check": name, "ok": bool(ok)}
    if detail:
        c["detail"] = detail
    return c


def _result(checked: list[dict]) -> dict:
    return {
        "stage": "hil_verify",
        # 空检查列表=无证据可判 → 如实 failed（宁可失败不打假通过）
        "result": "pass" if (checked and all(c["ok"] for c in checked)) else "failed",
        "mode": "simulated",
        "checked": checked,
        "at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }


def verify_drone_mission(local_sha256: str, ack: dict | None,
                         error: str | None = None) -> dict:
    """无人机链预检（.waypoints / flight_plan 下发后调用）。

    - `mission_upload_ack`：网关 upload 返回 ok（下发失败时 ack=None → 如实 failed）；
    - `sha256_upload_reconcile`：upload 回执摘要 == 平台侧产物字节摘要；
    - `loaded_reconcile`：loaded 回读对账已完成（upload_mission 对账通过才置位）；
    - `mission_parse_nonempty`：任务可解析且航点数 > 0（网关 ack items，与平台侧
      解析口径同源——网关解析失败根本不会 ack）。
    """
    checked: list[dict] = []
    if error:
        checked.append(_check("downlink_error", False, error))
    if ack is not None:
        checked.append(_check("mission_upload_ack", bool(ack.get("ok")),
                              f"items={ack.get('items')}"))
        checked.append(_check("sha256_upload_reconcile",
                              ack.get("sha256") == local_sha256,
                              f"ack={str(ack.get('sha256'))[:12]}… local={local_sha256[:12]}…"))
        checked.append(_check("loaded_reconcile", bool(ack.get("reconciled")),
                              f"loaded_at={ack.get('loaded_at')}"))
        items = ack.get("items")
        checked.append(_check("mission_parse_nonempty",
                              isinstance(items, int) and items > 0, f"items={items}"))
    return _result(checked)


def verify_dog_deploy(local_sha256: str, ack: dict | None,
                      pkg_consistent: bool, error: str | None = None) -> dict:
    """狗端链预检（策略包三件套下发后调用）。

    - `pkg_consistency`：manifest ↔ runtime 对齐（load_policy_pkg 已强制，此处留痕）；
    - `policy_deploy_ack`：网关 deploy 返回 ok（含 W0..b2 结构校验）；
    - `sha256_deploy_reconcile`：deploy 回执摘要（gateway_deploy_sha256）== 平台侧
      policy.npz 字节摘要；回执缺失（旧网关）→ 如实 failed。
    """
    checked: list[dict] = []
    if error:
        checked.append(_check("downlink_error", False, error))
    checked.append(_check("pkg_consistency", pkg_consistent))
    if ack is not None:
        # deploy_policy_pkg 返回 {name, deployed, meta_sent, gateway_deploy_sha256}
        # （POST 非 2xx 时已 raise_for_status，走到这里即网关 deploy 成功）
        checked.append(_check("policy_deploy_ack", bool(ack.get("deployed")),
                              f"deployed={ack.get('deployed')} meta_sent={ack.get('meta_sent')}"))
        gw_sha = ack.get("gateway_deploy_sha256")
        checked.append(_check("sha256_deploy_reconcile", gw_sha == local_sha256,
                              f"ack={str(gw_sha)[:12]}… local={local_sha256[:12]}…"))
    return _result(checked)

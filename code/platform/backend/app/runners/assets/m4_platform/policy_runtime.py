# M4 平台自持训练包 · 狗端策略运行配置下发物 policy_runtime.json（票 119）
# 定位：一次狗端下发三件套的第三件——policy.npz + policy_manifest.json + policy_runtime.json
# 同版本、同载体（机载计算单元；今日由本机 Mock 网关 127.0.0.1:8420 顶替该载体，HTTP 传输，
# 通路见票 119「下发通路说明」）。控制参数从 robots/cmds/本模块常量取，不另立魔数。
# 本模块只依赖 numpy/json（不 import mujoco），backend pytest 可按路径加载；
# CTRL_DT / FALL_TILT_DEG 权威定义在此，env_velocity 反向引用（单一来源）。
# kp/kd 只随包携带：真机由机载计算单元消费，仿真侧仍用 robots.py 现值（票 119 非目标）。
import argparse
import json
from pathlib import Path

from cmds import CMD_HIGH, CMD_LOW
from robots import JOINT_NAMES, get_robot

CTRL_DT = 0.02        # 50Hz 控制周期（sim dt 0.002 × frame_skip 10）
FALL_TILT_DEG = 50.0  # 倾角超限=摔（env 终止口径，亦作安全阈值随包下发）
ACTION_CLIP = 1.0     # 网关/前向输出的动作裁剪幅（env step 同口径）
SCHEMA_VERSION = 1

# 网关今日内置默认（票 89 CLI 缺省值）：runtime 缺失时执行侧按这套跑，不阻塞旧包
WATCHDOG_TIMEOUT_S = 0.5
FENCE_DEFAULT_M = 0.0
MAX_TASK_S = 30.0

CMD_AXES = ("vx", "vy", "wyaw")


def build_policy_runtime(robot_key: str, name: str) -> dict:
    """组装 runtime 配置 dict（字段值全部取自权威来源，不另立魔数）。"""
    r = get_robot(robot_key)
    return {
        "schema_version": SCHEMA_VERSION,
        "name": name,
        "robot": r.title,
        "control": {
            "ctrl_dt_s": CTRL_DT,
            "control_hz": round(1.0 / CTRL_DT),
            "act_scale": float(r.act_scale),
            "action_clip": ACTION_CLIP,
        },
        "command": {
            "axes": list(CMD_AXES),
            "cmd_low": [float(v) for v in CMD_LOW],
            "cmd_high": [float(v) for v in CMD_HIGH],
        },
        "joint_pd": {
            "joint_order": list(JOINT_NAMES),
            "kp": [float(v) for v in r.pd_kp],
            "kd": [float(v) for v in r.pd_kd],
            "carrier_only": True,  # 真机由机载计算单元消费；仿真侧不改 env PD（票 119 边界）
        },
        "safety": {
            "watchdog_timeout_s": WATCHDOG_TIMEOUT_S,
            "fence_default_m": FENCE_DEFAULT_M,
            "max_task_s": MAX_TASK_S,
            "fall_z_m": float(r.fall_z),
            "fall_tilt_deg": FALL_TILT_DEG,
        },
        "io": {
            "obs_layout_ref": "policy_manifest.json#obs_layout",
            "act_layout_ref": "policy_manifest.json#act_dim",
        },
    }


def write_policy_runtime(out_dir: Path, robot_key: str) -> Path:
    """训练导出与存量回填共用：写 <out_dir>/policy_runtime.json（覆盖式，幂等，不动 npz/manifest）。"""
    rt = build_policy_runtime(robot_key, out_dir.name)
    path = out_dir / "policy_runtime.json"
    path.write_text(json.dumps(rt, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="生成/回填 policy_runtime.json（现役 run 免重训补齐）")
    ap.add_argument("--robot", choices=("b2", "go2"), required=True)
    ap.add_argument("--run", required=True, help="相对本包的 run 目录，如 runs/m4_vel_b2_v1")
    a = ap.parse_args()
    out = (Path(__file__).resolve().parent / a.run).resolve()
    p = write_policy_runtime(out, a.robot)
    print(f"[runtime] 已写 {p}")

# M4 平台自持训练包 · Policy Profile 声明式策略档案推理器（票 213 定案②/③ · 票 214 实现）
# 定案要点（票 213 Resolution，实现逐条对照）：
#   - 三后端全量：legacy_npz（旧两层 tanh MLP 基线）/ torchscript（rl_sar .pt）/
#     onnxruntime（moe_cts_77k 等 ONNX）；onnxruntime 缺包时清晰报错（仅该后端需要）。
#   - 档案 JSON（policies/<name>/profile.json）全量声明：backend、obs_terms/obs_scales/
#     clip_obs（按名组装，吸收 rl_sar=ω,g,cmd,q,dq,a 与本地=g,ω,cmd,q,dq,a 顺序差异）、
#     history_length + history_layout（frame_major_newest_first=himloco 型 /
#     term_major_oldest_first=moe_cts 型，两档互斥）、joint_order（FR/FL/RR/RL 或
#     FL/FR/RL/RR 按名查表重排，杜绝硬编码下标）、control{default_dof_pos(12)/
#     action_scale(12)/action_clip/rl_kp(12)/rl_kd(12)/torque_limits(12)/ctrl_dt/spawn_z}、
#     follower（pure_pursuit 跟随律参数，票 213 定案④）。
#   - 契约红线三条（票 211 调研实测坑位，违反即 fail-fast 拒绝装载）：
#     ① 外部策略 action_clip=±100（沿旧 ±1.0 会动作饱和无法抬腿）；
#     ② rl_sar 髋关节 action_scale=0.125 逐关节缩放（非统一值）；
#     ③ PD 必须随档案走——B2 档案 kp=160/kd=5.0 全 12 关节，禁用 robots.py 本地
#        [150,300,400]（过刚震荡）。runtime 由网关把 control 覆盖进 env（set_profile_control）。
#   - obs 组装与闭环公式 = 票 211 本仓实测探针（runs/211_policy_probe/probe_rl_sar.py，
#     22/22 指令 0 摔的权威口径）逐式对齐：proj_g=Rᵀ·[0,0,-1]、dof_pos=(q−default)·scale、
#     逐帧 clip ±clip_obs、q_target=default+action_scale·act、τ=kp(q_t−q)−kd·dq 逐 sim 步。
# 纯 stdlib+numpy 壳（后端按需懒加载 torch/onnxruntime），backend pytest 可按路径直测。
import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

POLICIES_DIR = Path(__file__).resolve().parent / "policies"

BACKENDS = ("legacy_npz", "torchscript", "onnxruntime")
HISTORY_LAYOUTS = ("frame_major_newest_first", "term_major_oldest_first")
JOINT_ORDERS = {
    "FR/FL/RR/RL": ("FR", "FL", "RR", "RL"),
    "FL/FR/RL/RR": ("FL", "FR", "RL", "RR"),
}
PARTS = ("hip", "thigh", "calf")
OBS_TERM_DIMS = {"ang_vel": 3, "gravity_vec": 3, "commands": 3,
                 "dof_pos": 12, "dof_vel": 12, "actions": 12}


class PolicyProfileError(RuntimeError):
    """档案缺失/契约违规（fail-fast 拒绝装载——宁可不起步，不带病上线）。"""


@dataclass(frozen=True)
class ProfileControl:
    """PD 内环档案覆盖（红线③：PD 随档案走）。None 覆盖=既有 robots.py 本地口径逐位不变。"""
    default_dof_pos: np.ndarray   # (12,) 策略默认站姿（q_target 基准 + reset 落位）
    action_scale: np.ndarray      # (12,) 逐关节动作缩放（红线②）
    action_clip: float            # 动作裁剪幅（红线①：外部策略 ±100）
    rl_kp: np.ndarray             # (12,) 档案 PD 刚度
    rl_kd: np.ndarray             # (12,) 档案 PD 阻尼
    torque_limits: np.ndarray     # (12,) 力矩上限（ctrlrange 之内再钳一道）
    ctrl_dt: float = 0.02         # 控制周期（50Hz）
    spawn_z: float | None = None  # reset 出生高度（None=robots.py 站姿解算值）


def load_profile(name_or_path: str | Path, pkg_dir: Path | None = None) -> dict:
    """读档案 JSON（fail-fast 全键校验）。name → <pkg>/policies/<name>/profile.json。"""
    p = Path(name_or_path)
    if not p.suffix:
        base = (pkg_dir or POLICIES_DIR.parent) / "policies" / str(name_or_path)
        p = base / "profile.json"
    if not p.is_file():
        raise PolicyProfileError(f"策略档案不存在: {p}")
    try:
        prof = json.loads(p.read_text(encoding="utf-8"))
    except ValueError as e:
        raise PolicyProfileError(f"档案 JSON 损坏: {p}({e})") from e
    for key in ("name", "backend", "weights", "obs_terms", "joint_order", "control"):
        if key not in prof:
            raise PolicyProfileError(f"档案缺必配键 {key!r}: {p}")
    if prof["backend"] not in BACKENDS:
        raise PolicyProfileError(f"backend 须为 {BACKENDS}，收到 {prof['backend']!r}")
    if prof["joint_order"] not in JOINT_ORDERS:
        raise PolicyProfileError(f"joint_order 须为 {sorted(JOINT_ORDERS)}，收到 {prof['joint_order']!r}")
    for t in prof["obs_terms"]:
        if t not in OBS_TERM_DIMS:
            raise PolicyProfileError(f"未知 obs_term {t!r}（可选 {sorted(OBS_TERM_DIMS)}）")
    hl = int(prof.get("history_length", 1))
    layout = prof.get("history_layout")
    if hl > 1 and layout not in HISTORY_LAYOUTS:
        raise PolicyProfileError(
            f"history_length={hl} 须配 history_layout ∈ {HISTORY_LAYOUTS}（两档互斥），收到 {layout!r}")
    if hl == 1 and layout is not None:
        raise PolicyProfileError("单帧档案（history_length=1）不得声明 history_layout")
    _validate_control(prof["control"], p)
    return prof


def _validate_control(c: dict, src: Path) -> None:
    for key, n in (("default_dof_pos", 12), ("action_scale", 12),
                   ("rl_kp", 12), ("rl_kd", 12), ("torque_limits", 12)):
        v = np.asarray(c.get(key), dtype=np.float64)
        if v.shape != (n,):
            raise PolicyProfileError(f"control.{key} 须 {n} 维，收到 shape={v.shape}: {src}")
    if not c.get("action_clip"):
        raise PolicyProfileError(f"control.action_clip 缺失: {src}")


def list_profiles(pkg_dir: Path | None = None) -> list[dict]:
    """枚举 policies/*/profile.json 摘要（切换面/前端可见性用，不装载权重）。"""
    base = (pkg_dir or POLICIES_DIR.parent) / "policies"
    out = []
    if base.is_dir():
        for pj in sorted(base.glob("*/profile.json")):
            try:
                prof = json.loads(pj.read_text(encoding="utf-8"))
                out.append({"name": prof.get("name", pj.parent.name),
                            "backend": prof.get("backend"),
                            "robot": prof.get("robot"),
                            "title": prof.get("title"),
                            "license": prof.get("license")})
            except (ValueError, OSError):
                continue
    return out


def _joint_permutations(joint_order: str, joint_names_env) -> tuple[np.ndarray, np.ndarray]:
    """策略序 ↔ 环境执行器序按名换表。返回 (env_idx_for_policy, policy_idx_for_env)：
    obs 重排 q_pol = q_env[env_idx_for_policy]；动作还原 a_env = a_pol[policy_idx_for_env]。"""
    env_names = list(joint_names_env)
    pol_legs = JOINT_ORDERS[joint_order]
    pol_names = [f"{leg}_{part}_joint" for leg in pol_legs for part in PARTS]
    if len(env_names) != 12:
        raise PolicyProfileError(f"环境执行器关节须 12，收到 {len(env_names)}")
    lookup = {n: i for i, n in enumerate(env_names)}
    missing = [n for n in pol_names if n not in lookup]
    if missing:
        raise PolicyProfileError(f"环境关节名缺 {missing[:3]}…（joint_order 换表失败）")
    env_idx = np.array([lookup[n] for n in pol_names], dtype=np.int64)
    pol_idx = np.argsort(env_idx).astype(np.int64)
    return env_idx, pol_idx


class PolicyRunner:
    """档案推理器：act(env, eff_cmd) → 环境执行器序动作（已裁剪）。
    obs 由原始仿真状态按档案组装（不经 env._obs 的本地布局），关节序按名换表。"""

    def __init__(self, profile: dict, joint_names_env, pkg_dir: Path | None = None):
        self.profile = profile
        self.name = profile["name"]
        self.backend = profile["backend"]
        self.robot = profile.get("robot")
        self.obs_terms = list(profile["obs_terms"])
        scales = profile.get("obs_scales") or {}
        self.obs_scales = {t: np.asarray(scales.get(t, 1.0), dtype=np.float64).ravel()
                           for t in self.obs_terms}
        self.clip_obs = float(profile.get("clip_obs", 100.0))
        self.obs_dim = int(profile.get("obs_dim", 0)) or None
        self.history_length = int(profile.get("history_length", 1))
        self.history_layout = profile.get("history_layout")
        self.follower_cfg = profile.get("follower") or None
        c = profile["control"]
        self.control = ProfileControl(
            default_dof_pos=np.asarray(c["default_dof_pos"], dtype=np.float64),
            action_scale=np.asarray(c["action_scale"], dtype=np.float64),
            action_clip=float(c["action_clip"]),
            rl_kp=np.asarray(c["rl_kp"], dtype=np.float64),
            rl_kd=np.asarray(c["rl_kd"], dtype=np.float64),
            torque_limits=np.asarray(c["torque_limits"], dtype=np.float64),
            ctrl_dt=float(c.get("ctrl_dt", 0.02)),
            spawn_z=(float(c["spawn_z"]) if c.get("spawn_z") is not None else None))
        self._env_idx, self._pol_idx = _joint_permutations(profile["joint_order"], joint_names_env)
        self._frame_dim = sum(OBS_TERM_DIMS[t] for t in self.obs_terms)
        if self.obs_dim is None:
            self.obs_dim = self._frame_dim * self.history_length
        expected = self._frame_dim * self.history_length
        if self.obs_dim != expected:
            raise PolicyProfileError(
                f"obs_dim={self.obs_dim} 与 obs_terms×history={expected} 不符（契约漂移 fail-fast）")
        weights = (pkg_dir or POLICIES_DIR.parent) / profile["weights"]
        if not weights.is_file():
            raise PolicyProfileError(f"权重文件不存在: {weights}")
        self.weights_path = weights
        self.weights_sha256 = hashlib.sha256(weights.read_bytes()).hexdigest()
        self._forward = {"legacy_npz": self._load_legacy_npz,
                         "torchscript": self._load_torchscript,
                         "onnxruntime": self._load_onnxruntime}[self.backend](weights)
        self.reset()

    # ---- 后端装载（懒依赖；缺包清晰报错） ----

    def _load_legacy_npz(self, path: Path):
        z = np.load(str(path))
        for k in ("W0", "b0", "W1", "b1", "W2", "b2"):
            if k not in z.files:
                raise PolicyProfileError(f"npz 策略包缺 {k}: {path}")
        w = {k: z[k].astype(np.float32) for k in z.files}
        if int(w["W0"].shape[1]) != self.obs_dim:
            raise PolicyProfileError(
                f"npz obs 维 {int(w['W0'].shape[1])} ≠ 档案 obs_dim {self.obs_dim}: {path}")

        def fwd(x: np.ndarray) -> np.ndarray:
            h = np.tanh(x @ w["W0"].T + w["b0"])
            h = np.tanh(h @ w["W1"].T + w["b1"])
            return h @ w["W2"].T + w["b2"]
        return fwd

    def _load_torchscript(self, path: Path):
        try:
            import torch
        except ImportError as e:
            raise PolicyProfileError(f"torchscript 后端需要 torch: {e}") from e
        model = torch.jit.load(str(path), map_location="cpu")
        model.eval()

        def fwd(x: np.ndarray) -> np.ndarray:
            with torch.no_grad():
                out = model(torch.from_numpy(x[None].astype(np.float32)))
            return out.cpu().numpy().ravel().astype(np.float64)
        return fwd

    def _load_onnxruntime(self, path: Path):
        try:
            import onnxruntime as ort
        except ImportError as e:
            raise PolicyProfileError(
                f"onnxruntime 后端需要 onnxruntime（pip install onnxruntime）: {e}") from e
        sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        iname = sess.get_inputs()[0].name

        def fwd(x: np.ndarray) -> np.ndarray:
            return sess.run(None, {iname: x[None].astype(np.float32)})[0].ravel().astype(np.float64)
        return fwd

    # ---- 生命周期 ----

    def reset(self) -> None:
        self._last_act = np.zeros(12, dtype=np.float64)   # 策略关节序
        self._hist: list[list[np.ndarray]] = []           # 逐帧 obs 段（策略关节序）

    def act(self, env, eff_cmd) -> np.ndarray:
        """读 env 原始状态 → 档案组装 obs → 后端前向 → 裁剪 → 环境执行器序动作。
        legacy_npz 例外：obs 直取 env._obs()（本地布局=该后端训练契约），仅注入 eff。"""
        if self.backend == "legacy_npz":
            obs = np.asarray(env._obs(), dtype=np.float64).ravel()
            if obs.shape[0] != self.obs_dim:
                raise PolicyProfileError(
                    f"env obs 维 {obs.shape[0]} ≠ 档案 obs_dim {self.obs_dim}（obs 开关漂移 fail-fast）")
            obs[6:9] = np.asarray(eff_cmd, dtype=np.float64)[:3]
            frame = obs
            self._debug_frame = frame.copy()
            act = np.clip(self._forward(frame.astype(np.float32)),
                          -self.control.action_clip, self.control.action_clip)
            self._last_act = act
            return act[self._pol_idx]
        d = env.data
        q_env = np.asarray(d.qpos[env.qa], dtype=np.float64)
        dq_env = np.asarray(d.qvel[env.qv], dtype=np.float64)
        gyro = np.asarray(d.sensordata[env.gyro_adr: env.gyro_adr + 3], dtype=np.float64)
        rot = np.asarray(d.site_xmat[env.imu_sid], dtype=np.float64).reshape(3, 3)
        proj_g = rot.T @ np.array([0.0, 0.0, -1.0])
        cmd = np.asarray(eff_cmd, dtype=np.float64).ravel()[:3]
        q_pol, dq_pol = q_env[self._env_idx], dq_env[self._env_idx]
        rel = self.control.default_dof_pos
        raw = {"ang_vel": gyro, "gravity_vec": proj_g, "commands": cmd,
               "dof_pos": q_pol - rel, "dof_vel": dq_pol, "actions": self._last_act}
        parts = []
        for t in self.obs_terms:
            v = np.asarray(raw[t], dtype=np.float64).ravel()
            s = np.broadcast_to(self.obs_scales[t], v.shape)
            parts.append(v * s)
        frame_cat = np.concatenate(parts)
        frame_cat = np.clip(frame_cat, -self.clip_obs, self.clip_obs)
        frame = [np.array(x, dtype=np.float64) for x in
                 np.split(frame_cat, np.cumsum([OBS_TERM_DIMS[t] for t in self.obs_terms])[:-1])]
        self._debug_frame = frame_cat.copy()
        if self.history_length > 1:
            self._hist.append(frame)
            if len(self._hist) > self.history_length:
                self._hist.pop(0)
            elif len(self._hist) < self.history_length:
                # 首 act 填充：票 211 探针同式（首帧回填整窗，零动作缓冲起步语义）
                while len(self._hist) < self.history_length:
                    self._hist.insert(0, frame)
            if self.history_layout == "frame_major_newest_first":
                obs_in = np.concatenate([np.concatenate(f) for f in reversed(self._hist)])
            else:  # term_major_oldest_first
                obs_in = np.concatenate([np.concatenate([f[i] for f in self._hist])
                                         for i in range(len(frame))])
        else:
            obs_in = frame_cat
        act = np.clip(self._forward(obs_in.astype(np.float32)),
                      -self.control.action_clip, self.control.action_clip)
        self._last_act = act
        return act[self._pol_idx]

    def debug_last_frame(self) -> np.ndarray:
        """最近一帧已组装 obs（策略序拼接序；测试对账用）。"""
        return getattr(self, "_debug_frame", np.zeros(0))


def load_policy_runner(name_or_path: str | Path, joint_names_env,
                       pkg_dir: Path | None = None) -> PolicyRunner:
    """档案名 → 校验装载 → PolicyRunner（网关唯一入口）。"""
    prof = load_profile(name_or_path, pkg_dir=pkg_dir)
    base = (pkg_dir or POLICIES_DIR.parent)
    return PolicyRunner(prof, joint_names_env, pkg_dir=base)

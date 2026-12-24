# M4 I2 · B2 地形通过性 gymnasium 环境（MuJoCo + PD 位置内环）
# RL 设计参考 legged_gym / unitree_rl_gym（obs=重力投影+角速度+速度指令+关节状态+上帧动作；动作=关节位置偏移）
# 注意：qpos 关节序 (FL,FR,RL,RR) ≠ 执行器序 (FR,FL,RR,RL)，状态读写一律走按名解析的 qa/qv/aa
import sys
from pathlib import Path

import gymnasium as gym
import numpy as np

M4_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(M4_DIR))

import mujoco

from b2_common import (
    CTRL_RANGE,
    JOINT_NAMES,
    PD_KD,
    PD_KP,
    SPAWN_QPOS,
    STANCE_Q,
    ensure_b2_copy,
    foot_geom_ids,
    joint_indices,
    write_scene,
)
from terrain import PAD_START, apply_feature, feature_length, make_terrain_scene, sample_params

CTRL_DT = 0.02  # 50Hz（sim dt 0.002 × frame_skip 10）
FRAME_SKIP = 10
ACT_SCALE = 0.4  # 动作→关节位置偏移幅度 [rad]
MAX_STEPS = 500  # 10s 一条
FALL_Z = 0.18
FALL_TILT_DEG = 50.0


class B2TerrainEnv(gym.Env):
    """速度跟踪越障：随机特征条带，成功=越过 x_finish，摔倒=终止失败。"""

    metadata = {"render_modes": []}

    def __init__(self, seed: int = 0, feature_probs: dict | None = None):
        super().__init__()
        ensure_b2_copy()
        self.rng = np.random.default_rng(seed)
        probs = feature_probs or {"flat": 1.0, "ramp": 1.0, "stairs": 1.0, "rough": 1.0}
        s = sum(probs.values())
        self._kinds = list(probs)
        self._kind_p = [probs[k] / s for k in self._kinds]

        scene = make_terrain_scene(f"m4_env_{seed}")
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.scene_path = str(scene)

        self.qa, self.qv, self.aa = joint_indices(self.model)
        self.foot_gids = foot_geom_ids(self.model)
        self.imu_sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.gyro_adr = int(self.model.sensor_adr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")])
        self._home_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "home")
        self._jnt_ids = np.array([mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINT_NAMES])
        self._jnt_lo = self.model.jnt_range[self._jnt_ids][:, 0] + 0.03
        self._jnt_hi = self.model.jnt_range[self._jnt_ids][:, 1] - 0.03
        self._mass0 = self.model.body_mass.copy()
        self._fric0 = self.model.geom_friction.copy()

        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(45,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(12,), dtype=np.float32)
        self._last_act = np.zeros(12)
        self._cmd = np.array([0.7, 0.0, 0.0])
        self._x_prev = 0.0
        self._x_finish = 10.0
        self._kp, self._kd, self._strength = PD_KP.copy(), PD_KD.copy(), 1.0
        self._kind = "flat"

    # ---- 提取 ----
    def _tilt_deg(self) -> float:
        w, x, y, z = self.data.qpos[3:7]
        roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        return float(np.degrees(max(abs(roll), abs(pitch))))

    def _obs(self) -> np.ndarray:
        q = (self.data.qpos[self.qa] - STANCE_Q) / 0.5
        dq = self.data.qvel[self.qv] / 5.0
        gyro = self.data.sensordata[self.gyro_adr : self.gyro_adr + 3] / 2.0
        R = self.data.site_xmat[self.imu_sid].reshape(3, 3)
        proj_g = R.T @ np.array([0.0, 0.0, -1.0])
        return np.concatenate([proj_g, gyro, self._cmd, q, dq, self._last_act]).astype(np.float32)

    def _randomize(self):
        mu = float(self.rng.uniform(0.5, 1.25))
        self.model.geom_friction[:] = self._fric0
        for g in range(self.model.ngeom):
            if self.model.geom_contype[g] != 0:
                self.model.geom_friction[g, 0] = mu
        self.model.body_mass[:] = self._mass0 * float(self.rng.uniform(0.95, 1.05))
        self._kp = PD_KP * float(self.rng.uniform(0.9, 1.1))
        self._kd = PD_KD * float(self.rng.uniform(0.9, 1.1))
        self._strength = float(self.rng.uniform(0.85, 1.0))

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)  # 评估可复现：地形/动力学/出生全部随 seed 走
        self._kind = str((options or {}).get("feature")) or str(self.rng.choice(self._kinds, p=self._kind_p))
        self._x_finish = apply_feature(self.model, self._kind, self.rng)
        self._randomize()
        mujoco.mj_resetDataKeyframe(self.model, self.data, self._home_id)
        self.data.qpos[7:] = STANCE_Q + self.rng.normal(0, 0.05, 12)
        self.data.qpos[2] = 0.7 * np.cos(STANCE_Q[1]) + 0.032 + 0.01
        self.data.qpos[0] = 0.0
        self.data.qvel[:] = 0
        self._cmd = np.array([float(self.rng.uniform(0.45, 0.9)), 0.0, 0.0])
        self._last_act[:] = 0
        self._steps = 0
        self._x_prev = float(self.data.qpos[0])
        mujoco.mj_forward(self.model, self.data)
        return self._obs(), {"feature": self._kind, "x_finish": self._x_finish, "cmd_vx": float(self._cmd[0])}

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=np.float64).ravel(), -1.0, 1.0)
        self._last_act = a.copy()
        q_target = np.clip(STANCE_Q + ACT_SCALE * a, self._jnt_lo, self._jnt_hi)
        tau = None
        for _ in range(FRAME_SKIP):
            q = self.data.qpos[self.qa]
            dq = self.data.qvel[self.qv]
            tau = self._kp * (q_target - q) - self._kd * dq
            self.data.ctrl[self.aa] = np.clip(tau * self._strength, CTRL_RANGE[:, 0], CTRL_RANGE[:, 1])
            mujoco.mj_step(self.model, self.data)
        self._steps += 1
        x = float(self.data.qpos[0])
        vx = (x - self._x_prev) / CTRL_DT
        self._x_prev = x
        z = float(self.data.qpos[2])
        tilt = self._tilt_deg()

        fell = z < FALL_Z or tilt > FALL_TILT_DEG
        success = x > self._x_finish
        terminated = bool(fell or success)
        truncated = bool(self._steps >= MAX_STEPS and not terminated)

        reward = (
            1.0 * vx
            + 0.5
            + 0.3 * max(0.0, 1.0 - tilt / 45.0)
            - 0.002 * float(np.abs(tau * dq).sum()) / 12.0
        )
        if success:
            reward += 8.0
        if fell:
            reward -= 5.0
        info = {"success": success, "fall": fell, "x": x, "x_finish": self._x_finish,
                "vx": vx, "tilt_deg": tilt, "feature": self._kind,
                "progress": float(np.clip(x / self._x_finish, 0, 1))}
        if terminated or truncated:
            info["terminal_result"] = "success" if success else ("fall" if fell else "timeout")
        return self._obs(), float(reward), terminated, truncated, info

    def render_frame(self, width=640, height=480, follow=True) -> np.ndarray:
        """证据渲染（仅评估用；训练子进程不调用）。"""
        mujoco.mj_forward(self.model, self.data)
        if not hasattr(self, "_renderer"):
            self._renderer = mujoco.Renderer(self.model, height=height, width=width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        x = float(self.data.qpos[0])
        cam.lookat[:] = [x, 0.0, 0.4]
        cam.distance, cam.azimuth, cam.elevation = 4.0, -90, -12
        self._renderer.update_scene(self.data, camera=cam)
        return self._renderer.render().copy()

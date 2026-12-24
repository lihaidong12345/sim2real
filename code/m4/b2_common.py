# M4 共享：B2 模型路径/常量/场景 XML 生成
# 模型出处：https://github.com/unitreerobotics/unitree_mujoco (unitree_robots/b2, 浅克隆于 code/third_party/)
# 说明：MuJoCo 的 meshdir 相对主 XML 目录解析，故场景 XML 必须生成在 b2 模型目录内（include "b2.xml"）
import shutil
from pathlib import Path

import numpy as np

M4_DIR = Path(__file__).resolve().parent
ASSETS_DIR = M4_DIR / "assets"
B2_SRC_DIR = M4_DIR.parent / "third_party" / "unitree_mujoco" / "unitree_robots" / "b2"
B2_DIR = ASSETS_DIR / "b2"  # 同步副本，场景 XML 生成于此
B2_XML = B2_DIR / "b2.xml"
SYNC_MARKER = B2_DIR / ".m4_sync_v3"  # 同步版本标记（变更补丁后 +1 强制重同步）
FOOT_FRICTION = 1.0  # 官方 0.4 过滑，站姿易散架；训练地形也在 0.4-1.25 随机化
# B2 官方 XML 视觉 mesh geom 显式 group 1，与场景静态几何同组；雷达掩码
# RAY_GROUP_SCENE=[0,1,0,0,0,0] 会把狗自身腿/机身当环境目标（127 复盘自遮挡）。
# 同步时改到 group 2（视觉专用组），渲染不受影响；详见 m4_platform/robots.py。
VISUAL_GROUP_FROM = 'contype="0" conaffinity="0" group="1"'
VISUAL_GROUP_TO = 'contype="0" conaffinity="0" group="2"'

N_JOINTS = 12
LEG_ORDER = ("FR", "FL", "RR", "RL")
JOINT_NAMES = tuple(f"{leg}_{part}_joint" for leg in LEG_ORDER for part in ("hip", "thigh", "calf"))
ACT_NAMES = tuple(f"{leg}_{part}" for leg in LEG_ORDER for part in ("hip", "thigh", "calf"))
CTRL_LIMITS = np.array([200.0, 200.0, 300.0] * 4)  # 官方 ctrlrange（hip/thigh ±200, calf ±300），按腿×4 拍平
CTRL_RANGE = np.stack([-CTRL_LIMITS, CTRL_LIMITS], axis=-1)
# 官方 home keyframe（b2.xml）：base xyz+quat(7) + 每腿 hip/thigh/calf（深蹲折叠姿态，PD 难托，仅作对照）
HOME_QPOS = np.array([0, 0, 0.5, 1, 0, 0, 0] + [0, 1.28, -2.84] * 4)
# 直立站姿（I1 几何解算）：thigh=θ, calf=-2θ ⇒ 足端正下方（x 偏移 0），站立高 0.7cosθ+足球半径0.032 ≈ 0.467m
STANCE_Q = np.array([0, 0.9, -1.8] * 4)
SPAWN_QPOS = np.array([0, 0, 0.47, 1, 0, 0, 0] + list(STANCE_Q))
# PD 内环增益（hip/thigh/calf），参考 legged_gym / unitree_rl_gym 风格，按 B2 量级取值并在 I1 冒烟验证
# 依据：直立站姿下膝关节杠杆 ~0.27m → 需 ~56 N·m 静态保持力矩；kp(calf)=400 时 Δq≈0.14 rad 可稳（kp=200 会屈膝失稳，见票据 14 日志）
PD_KP = np.array([150.0, 300.0, 400.0] * 4)
PD_KD = np.array([5.0, 8.0, 8.0] * 4)


def ensure_b2_copy(force: bool = False) -> Path:
    """把 third_party 的 b2 模型幂等同步到 code/m4/assets/b2/（不改动 third_party），并打足端摩擦补丁。"""
    if not B2_SRC_DIR.exists():
        raise FileNotFoundError(f"b2 模型源不存在: {B2_SRC_DIR}")
    if force or not SYNC_MARKER.exists():
        if B2_DIR.exists():
            shutil.rmtree(B2_DIR)
        shutil.copytree(B2_SRC_DIR, B2_DIR)
        xml_path = B2_DIR / "b2.xml"
        text = xml_path.read_text(encoding="utf-8")
        patched = text.replace('friction="0.4 0.005 0.0001"', f'friction="{FOOT_FRICTION} 0.005 0.0001"')
        assert patched != text, "未找到官方摩擦串，检查 b2.xml 是否变更"
        # 视觉 geom 移出 group 1（自遮挡修复；见模块头注释）
        n_vis = patched.count(VISUAL_GROUP_FROM)
        assert n_vis >= 20, f"b2.xml 视觉 geom 组标记数量异常: {n_vis}"
        patched = patched.replace(VISUAL_GROUP_FROM, VISUAL_GROUP_TO)
        xml_path.write_text(patched, encoding="utf-8")
        SYNC_MARKER.write_text(f"synced from {B2_SRC_DIR}; foot friction -> {FOOT_FRICTION}; "
                               f"visual geoms group 1->2 ({n_vis})\n", encoding="utf-8")
        print(f"[b2_common] 已同步模型副本（足端摩擦={FOOT_FRICTION}） -> {B2_DIR}")
    return B2_DIR


def joint_indices(model):
    """按 LEG_ORDER 顺序取关节的 qpos/qvel 地址与 actuator id（自校验与常量一致）。"""
    import mujoco

    qpos_adr, qvel_adr, act_adr = [], [], []
    for i, name in enumerate(JOINT_NAMES):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        assert jid >= 0, f"关节 {name} 不存在"
        qpos_adr.append(model.jnt_qposadr[jid])
        qvel_adr.append(model.jnt_dofadr[jid])
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, ACT_NAMES[i])
        assert aid >= 0, f"执行器 {ACT_NAMES[i]} 不存在"
        act_adr.append(aid)
        lo, hi = model.actuator_ctrlrange[aid]
        assert abs(lo - CTRL_RANGE[i, 0]) < 1e-6 and abs(hi - CTRL_RANGE[i, 1]) < 1e-6, (
            f"{ACT_NAMES[i]} ctrlrange 与常量不符: [{lo},{hi}]"
        )
    return np.array(qpos_adr), np.array(qvel_adr), np.array(act_adr)


def foot_geom_ids(model) -> np.ndarray:
    """足端定位：官方 MJCF 无 foot body，足端 = calf body 上的碰撞 sphere（r=0.032）。返回 geom id。"""
    import mujoco

    ids = []
    for leg in LEG_ORDER:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_calf")
        assert bid >= 0, f"{leg}_calf body 不存在"
        gids = [model.body_geomadr[bid] + k for k in range(model.body_geomnum[bid])]
        spheres = [g for g in gids if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
        assert spheres, f"{leg} calf 上应有足端 sphere geom"
        ids.append(spheres[-1])  # 足端球是 calf 上最后一个 sphere
    return np.array(ids)


def write_scene(name: str, worldbody_extra: str, statistic_extent: float = 1.2) -> Path:
    """在 b2 模型目录内生成场景 XML（平地 + 灯光 + 追加地形 geom）。返回路径。"""
    ensure_b2_copy()
    xml = f"""<mujoco model="b2 {name}">
  <include file="b2.xml"/>
  <statistic center="0 0 0.3" extent="{statistic_extent}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="-120" elevation="-25"/>
  </visual>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" rgba="0.35 0.4 0.45 1"/>
{worldbody_extra}
  </worldbody>
</mujoco>
"""
    path = B2_DIR / f"{name}.xml"
    path.write_text(xml, encoding="utf-8")
    return path


def make_flat_scene() -> Path:
    return write_scene("m4_flat", "")

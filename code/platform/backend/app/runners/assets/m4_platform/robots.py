# M4 平台自持训练包 · 机器人注册表（B2 / Go2）
# 模型出处 https://github.com/unitreerobotics/unitree_mujoco（浅克隆于 code/third_party/，只读）；
# 副本幂等同步进本包 robots/<name>/，场景 XML 必须生成在副本目录内（meshdir 相对主 XML 解析）。
# 票据 04 已核实：B2/Go2 执行器序一致 FR(hip,thigh,calf)→FL→RR→RL，obs/action 拓扑相同，
# 差异仅在限位/PD/默认姿态/扭矩——限位与执行器 ctrlrange 一律从模型读取，本表只放模型外口径。
# PD 依据：直立站姿静力平衡（膝关节杠杆×体重/4），B2 沿用 v1 实测值，Go2 按质量比缩放并在冒烟验证。
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
ROBOTS_DIR = PKG_DIR / "robots"
SYNC_MARKER = ".m4p_sync_v2"
FOOT_FRICTION = 1.0  # 官方 0.4 过滑（v1 同口径补丁）
# B2 官方 XML 把视觉 mesh geom 显式标成 group 1，与场景静态几何同组；雷达掩码
# RAY_GROUP_SCENE=[0,1,0,0,0,0] 因此把狗自身腿/机身当成环境目标（127 复盘：
# −0.25 层 81% 近场点是自遮挡）。同步时改到 group 2（视觉专用组，雷达/地面探针
# 均不打开），渲染不受影响（mjvOption 默认全组可见）。mj_ray 的 bodyexclude 只排
# 自身 body 不排子 body，故 group 重分配是首选。Go2 官方 XML 已用 class="visual"
# (group 2)，替换为空操作。
VISUAL_GROUP_FROM = 'contype="0" conaffinity="0" group="1"'
VISUAL_GROUP_TO = 'contype="0" conaffinity="0" group="2"'

LEG_ORDER = ("FR", "FL", "RR", "RL")
JOINT_NAMES = tuple(f"{leg}_{part}_joint" for leg in LEG_ORDER for part in ("hip", "thigh", "calf"))
ACT_NAMES = tuple(f"{leg}_{part}" for leg in LEG_ORDER for part in ("hip", "thigh", "calf"))
STANCE_Q = np.array([0, 0.9, -1.8] * 4)  # 两模型 home keyframe 同款直立站姿


def _third_party_robots() -> Path:
    for p in PKG_DIR.parents:
        cand = p / "third_party" / "unitree_mujoco" / "unitree_robots"
        if cand.is_dir():
            return cand
    raise FileNotFoundError("未找到 third_party/unitree_mujoco/unitree_robots（浅克隆缺失？）")


@dataclass(frozen=True)
class RobotConfig:
    key: str                      # b2 / go2
    title: str                    # unitree_b2 / unitree_go2（manifest 用）
    xml_name: str
    friction_patch: tuple[str, str]  # (官方串, 替换串)
    leg_len: float                # 大腿/小腿段长（站姿解算用，两段等长）
    foot_r: float                 # 足端球半径
    pd_kp: np.ndarray             # (12,) hip/thigh/calf × 4
    pd_kd: np.ndarray
    fall_z: float
    act_scale: float = 0.4

    @property
    def spawn_z(self) -> float:
        # 直立站姿足端正下方：z = 2·L·cos(θ) + 足端球半径，起浮 1cm 防 initialize 穿地
        return 2 * self.leg_len * float(np.cos(0.9)) + self.foot_r + 0.01

    @property
    def src_dir(self) -> Path:
        return _third_party_robots() / self.key

    @property
    def copy_dir(self) -> Path:
        return ROBOTS_DIR / self.key


B2 = RobotConfig(
    key="b2", title="unitree_b2", xml_name="b2.xml",
    friction_patch=('friction="0.4 0.005 0.0001"', f'friction="{FOOT_FRICTION} 0.005 0.0001"'),
    leg_len=0.35, foot_r=0.032,
    pd_kp=np.array([150.0, 300.0, 400.0] * 4),  # v1 实测（票据 14 日志：kp=200 会屈膝失稳）
    pd_kd=np.array([5.0, 8.0, 8.0] * 4),
    fall_z=0.18,
)
GO2 = RobotConfig(
    key="go2", title="unitree_go2", xml_name="go2.xml",
    friction_patch=('friction="0.4 0.02 0.01"', f'friction="{FOOT_FRICTION} 0.02 0.01"'),
    leg_len=0.213, foot_r=0.022,
    # 15.2kg 静力解算：足载 ~37N、膝关节杠杆 ~0.167m → 静扭矩 ~6.2N·m；kp 按质量比缩放 + 冒烟验证
    pd_kp=np.array([40.0, 80.0, 120.0] * 4),
    pd_kd=np.array([2.0, 4.0, 5.0] * 4),
    fall_z=0.12,
)
ROBOTS = {"b2": B2, "go2": GO2}


def get_robot(key: str) -> RobotConfig:
    if key not in ROBOTS:
        raise ValueError(f"未知机器人 {key!r}，可选 {sorted(ROBOTS)}")
    return ROBOTS[key]


def ensure_copy(robot: RobotConfig, force: bool = False) -> Path:
    """把 third_party 模型幂等同步到本包 robots/<key>/（不动 third_party），打足端摩擦补丁。"""
    if not robot.src_dir.exists():
        raise FileNotFoundError(f"{robot.key} 模型源不存在: {robot.src_dir}")
    marker = robot.copy_dir / SYNC_MARKER
    if force or not marker.exists():
        if robot.copy_dir.exists():
            shutil.rmtree(robot.copy_dir)
        shutil.copytree(robot.src_dir, robot.copy_dir)
        xml_path = robot.copy_dir / robot.xml_name
        text = xml_path.read_text(encoding="utf-8")
        old, new = robot.friction_patch
        patched = text.replace(old, new)
        assert patched != text, f"{robot.key}.xml 未找到官方摩擦串 {old}，模型可能已变更"
        # 视觉 geom 移出 group 1（自遮挡修复；见模块头注释）
        n_vis = patched.count(VISUAL_GROUP_FROM)
        if robot.key == "b2":
            assert n_vis >= 20, f"b2.xml 视觉 geom 组标记数量异常: {n_vis}"
        patched = patched.replace(VISUAL_GROUP_FROM, VISUAL_GROUP_TO)
        xml_path.write_text(patched, encoding="utf-8")
        marker.write_text(f"synced from {robot.src_dir}; foot friction -> {FOOT_FRICTION}; "
                          f"visual geoms group 1->2 ({n_vis})\n", encoding="utf-8")
        print(f"[robots] 已同步 {robot.key} 模型副本（足端摩擦={FOOT_FRICTION}） -> {robot.copy_dir}")
    return robot.copy_dir


def write_scene(robot: RobotConfig, name: str, worldbody_extra: str, statistic_extent: float = 3.0,
                statistic_center: str = "0 0 0.3", floor: bool = True, asset_extra: str = "") -> Path:
    """在模型副本目录内生成场景 XML（平地 + 灯光 + 追加地形 geom 槽位）。返回路径。
    票 117：新增 statistic_center/floor/asset_extra 参数（默认值=既有行为，训练路径零变化）——
    场景模式用 floor=False 自行决定地面（凸包 shell_floor / hfield / 兜底 plane），
    asset_extra 为顶层 <asset> 追加段（场景 mesh/hfield 声明）。"""
    ensure_copy(robot)
    floor_line = '    <geom name="floor" size="0 0 0.05" type="plane" rgba="0.35 0.4 0.45 1"/>\n' if floor else ""
    asset_block = f"  <asset>\n{asset_extra}\n  </asset>\n" if asset_extra else ""
    xml = f"""<mujoco model="{robot.key} {name}">
  <include file="{robot.xml_name}"/>
{asset_block}  <statistic center="{statistic_center}" extent="{statistic_extent}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="-120" elevation="-25"/>
  </visual>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
{floor_line}{worldbody_extra}
  </worldbody>
</mujoco>
"""
    path = robot.copy_dir / f"{name}.xml"
    # 票 189 刀 5 实勘：write_text 先截断后写非原子——8 worker 并发 spawn 下两个
    # kannonzaki worker 竞态（一方截断中另一方 from_xml_path 读到空文件=ParseXML
    # empty file，d5 首跑实锤；d1~d4 四跑侥幸未触发）。内容同则跳过写=稳态
    # （场景包/机器人未变）零写零竞态窗口，产物确定性生成逐位同=零行为变化。
    if path.exists() and path.read_text(encoding="utf-8") == xml:
        return path
    path.write_text(xml, encoding="utf-8")
    return path

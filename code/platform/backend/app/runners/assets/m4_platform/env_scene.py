# M4 平台自持训练包 · 场景跟踪环境（票 117 · 狗进 3D 场景）
# VelocityTrackingEnv 的场景化子类：世界几何换成 assets/scenes/<name>（scene_l0 装配），
# 地形槽位/特征采样/off_beam 全部不适用；obs 45 维布局与奖励口径与训练环境完全一致
# （策略包/网关前向协议不变）。spawn/环线来自 assets/scenes/<scene>/dog_loop.json（数据文件，
# 新场景零代码接入），缺失时 scene_l0.auto_spawn/auto_loop 兜底。
# 场景模式下 terminal_result 语义调整：fall 保持；撑满/超时不再沿用走廊 rms→success 判据
# （场景任务的成功 = 航点全部抵达，由评测器/跟随器口径定义），truncated 记 "truncated"。
import mujoco
import numpy as np
from gymnasium import Env as GymEnv

import scene_l0
from env_velocity import VelocityTrackingEnv, mirror_cmd  # noqa: F401 (刀 37 场景 reset 翻边)
from robots import STANCE_Q, get_robot

# 场景静态 geom 都在 group 1（scene_l0 生成），机器人视觉 geom 在 group 2（robots.py
# 同步补丁）、碰撞 geom 在 group 3——ground_z 探针只对 group 1 射线，避免打到狗自身。
RAY_GROUP_SCENE = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)


class SceneVelocityEnv(VelocityTrackingEnv):
    """三维场景速度跟踪：凸包/hfield 碰撞世界 + 任意 spawn 位姿 + 三维指令（外部注入）。"""

    def __init__(self, robot: str = "b2", scene: str = "replica_office_0", mode: str | None = None,
                 seed: int = 0, hfield_res: float = 0.05, waypoint_radius: float = 1.5,
                 dr_cfg: dict | None = None, gait_phase: bool = False, height_scan: bool = False,
                 dog_cfg: str | None = None, reward_cfg: dict | None = None,
                 drx_cfg: dict | None = None, obstacles: list[dict] | None = None):
        self.scene_name = scene
        # 票 128b:dog_cfg = 场景目录下的备用狗配置文件名(如 "dog_stress.json")——
        # 压测路线/spawn/逐场景数据键独立成文件,存量 dog_loop.json 回归路径不动。
        if dog_cfg:
            import json as _json
            p = scene_l0.scenes_root() / scene / dog_cfg
            cfg = _json.loads(p.read_text(encoding="utf-8"))
        else:
            cfg = scene_l0.load_dog_cfg(scene)
        # 票 117 决策门终局：L0 表示按场景类型分派——mode 显式参数 > dog_loop.json l0_mode
        # > 默认 mesh。室内摄影测量场景（office_0）hfield：凸包地板微几何卡脚实测
        # （两代策略 0.08m/10s vs hfield 1.4-3.3m/10s，5cm 网格平滑恰消除）；室外大场景
        # （kannonzaki）mesh：plane 兜底地面平滑可行走，结构全 3D 真实。
        if mode is None:
            mode = (cfg or {}).get("l0_mode", "mesh")
        self.scene_mode = mode
        # 票 218（票 217 定案 4）：未建图静态路障注入（None/空=既有行为逐位不变）
        info = scene_l0.build_scene(scene, mode=mode, robot_key=get_robot(robot).key,
                                    cfg=cfg, obstacles=obstacles)
        self.scene_info = info
        self.obstacles = list(info.get("obstacles") or [])

        # 票 128b:混合世界(mesh + l0_ground=terrain)info 同样携带 hfield 块——
        # 填充判定按 hfield 块存在性(hfield 模式与混合模式共用);ground_z 走射线
        # 路径(hull+hfield 同在 group 1,结构顶/悬挑探针语义保持 mesh 口径)。
        hf = info.get("hfield")
        if hf is not None:
            self.hfield_meta = hf
        spawn = None
        wps = None
        if cfg:
            spawn = cfg.get("spawn_enu")
            wps = cfg.get("waypoints_enu")
        if spawn is None:
            spawn = scene_l0.auto_spawn(scene, info)
        if wps is None:
            wps = scene_l0.auto_loop(scene, info, spawn[:2], radius=waypoint_radius)
        self.default_spawn = [float(v) for v in spawn[:3]]
        self.default_waypoints = [[float(p[0]), float(p[1])] for p in wps]

        xml_name = f"m4p_scene_{get_robot(robot).key}_{scene}"
        if self.obstacles:
            import hashlib as _hl
            import json as _js

            oh = _hl.sha256(_js.dumps(self.obstacles, sort_keys=True).encode("utf-8")).hexdigest()[:8]
            xml_name = f"{xml_name}_obs_{oh}"

        super().__init__(robot=robot, seed=seed,
                         extra_worldbody=info["extra"],
                         asset_extra=info.get("asset_extra", ""),
                         xml_name=xml_name,
                         statistic_center=info["statistic_center"],
                         statistic_extent=info["statistic_extent"],
                         floor=False, dr_cfg=dr_cfg, drx_cfg=drx_cfg,
                         # 票 195：部署现实轴透传（缺省 None = 双零缺省，既有路径零变化）
                         # 票 124 刀 1 / 票 130 刀 3：47/234 维策略在场景模式同口径出 obs
                         # （评测器按 manifest obs_dim 透传；默认 False = 既有 45 维零变化）
                         # 票 189：reward_cfg 全键透传（场景域训练复用训练配方原样，如 B4 的
                         # cmd_resample/nonzero_probs/足端奖励）；None = 既有两旗标合成口径零变化
                         reward_cfg=(dict(reward_cfg) if reward_cfg is not None else
                                     {k: True for k, on in
                                      (("gait_phase", gait_phase), ("height_scan", height_scan))
                                      if on} or None))
        self._kind = f"scene:{scene}"
        if hf is not None:
            self._fill_hfield(hf)
        if self.obstacles:
            # 纯 mesh 场景无 ground_terrain.npz 时，用 ray_ground 落地未定高程的路障
            changed = False
            for ob in self.obstacles:
                if ob.get("grounded"):
                    continue
                gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, ob["geom_name"])
                if gid < 0:
                    continue
                # 射线避开自身：临时移至极低处探地，再回填 center_z
                orig_z = float(self.model.geom_pos[gid, 2])
                self.model.geom_pos[gid, 2] = -100.0
                mujoco.mj_forward(self.model, self.data)
                gz = self.ground_z(float(ob["pos"][0]), float(ob["pos"][1]))
                gz_val = float(gz) if gz is not None else 0.0
                cz = gz_val + float(ob["size"][2]) * 0.5
                self.model.geom_pos[gid, 2] = cz if gz is not None else orig_z
                ob["ground_z"] = round(gz_val, 4)
                ob["center_z"] = round(float(self.model.geom_pos[gid, 2]), 4)
                ob["grounded"] = True
                changed = True
            if changed:
                mujoco.mj_forward(self.model, self.data)

    def _fill_hfield(self, hf: dict):
        """hfield 数据填充（程序化口径：elevation = data * z_max，行0=-y/列0=-x，实证见 scene_l0）。"""
        hid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_HFIELD, f"m4p_hf_{self.scene_name}")
        assert hid >= 0, "hfield 资产缺失"
        assert self.model.hfield_nrow[hid] == hf["nrow"] and self.model.hfield_ncol[hid] == hf["ncol"]
        self.model.hfield_data[:] = hf["heights"].ravel().astype(np.float64)
        self._hfield_bbox = (np.asarray(hf["bbox_min"]), np.asarray(hf["bbox_max"]))
        mujoco.mj_forward(self.model, self.data)

    # ---- 地面高度探针（spawn 支撑 / 指标用） ----
    def ground_z(self, x: float, y: float, z_from: float | None = None):
        if self.scene_mode == "hfield":
            lo, hi = self._hfield_bbox
            ncol, nrow = self.hfield_meta["ncol"], self.hfield_meta["nrow"]
            ix = int(round((x - lo[0]) / (hi[0] - lo[0]) * (ncol - 1)))
            iy = int(round((y - lo[1]) / (hi[1] - lo[1]) * (nrow - 1)))
            if not (0 <= ix < ncol and 0 <= iy < nrow):
                return None
            z_max = self.hfield_meta["z_max"]
            return float(self.hfield_meta["heights"][iy, ix] * z_max)
        if z_from is None:
            z_from = float(self.scene_info["bbox_max"][2]) + 1.0
        return scene_l0.ray_ground(self.model, self.data, x, y, z_from, geomgroup=RAY_GROUP_SCENE)

    def _scan_grid(self):
        """票 130 刀 3：场景扫描网格 = hfield 块（混合世界同样携带——kannonzaki
        dog_stress 实证；凸包结构不在地面网格内 = 扫描盲区，如实入册）。
        无 hfield（纯 mesh 场景）→ None = 扫描段恒零（平地假设，基类语义）。"""
        hf = getattr(self, "hfield_meta", None)
        if hf is None:
            return None
        lo, hi = self._hfield_bbox
        ncol, nrow = int(hf["ncol"]), int(hf["nrow"])
        return (hf["heights"], float(lo[0]), float(lo[1]),
                (float(hi[0]) - float(lo[0])) / (ncol - 1),
                (float(hi[1]) - float(lo[1])) / (nrow - 1),
                float(hf["z_max"]))

    def set_cmd(self, cmd) -> None:
        """跟随器/网关注入三维指令（场景模式 cmd 不来自 reset 采样）。"""
        self._cmd = np.asarray(cmd, dtype=np.float64)

    def reset(self, seed=None, options=None):
        """场景 reset：不走基类走廊特征采样（场景模式无 terrain 槽位，且不耗 RNG 抽取）；
        DR 随机化仍走基类 _randomize（全默认=名义值，行为与训练环境一致）。"""
        GymEnv.reset(self, seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)  # 评估可复现（与基类口径一致）
        self._randomize()
        opts = options or {}
        spawn = opts.get("spawn") or self.default_spawn
        x, y = float(spawn[0]), float(spawn[1])
        yaw = float(spawn[2]) if len(spawn) > 2 else 0.0
        if "spawn" not in opts:
            # 票 189 刀 9（候选②）：训练回合 spawn 随机化——盘内均匀偏移 + 朝向扰动
            # （评测显式 spawn 不受影响；两键默认 0 = 不抽随机数、固定 spawn 零变化）
            r = self._rw.spawn_jitter_m
            if r > 0.0:
                radius = r * np.sqrt(self.rng.random())
                ang = self.rng.uniform(0.0, 2.0 * np.pi)
                x += radius * np.cos(ang)
                y += radius * np.sin(ang)
            yawj = self._rw.spawn_yaw_jitter_rad
            if yawj > 0.0:
                yaw += self.rng.uniform(-yawj, yawj)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self._home_id)
        mujoco.mj_forward(self.model, self.data)  # 静态场景 kinematics 先就位，地面探针才可射线
        # 票 214：策略档案激活时落位/站姿随档案走（default_dof_pos≠STANCE_Q，如 rl_sar
        # [0,0.8,-1.5]+spawn_z 0.56）；None=既有 STANCE_Q/robots.spawn_z 口径逐位不变。
        _ctl = self._ctl
        base_q = _ctl.default_dof_pos if _ctl is not None else STANCE_Q
        spawn_h = (_ctl.spawn_z if (_ctl is not None and _ctl.spawn_z is not None)
                   else self.robot.spawn_z)
        gz = self.ground_z(x, y)
        base_z = (gz if gz is not None else 0.0) + spawn_h
        self.data.qpos[0:2] = [x, y]
        self.data.qpos[2] = base_z + 0.01
        self.data.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        q = base_q.copy()
        if opts.get("jitter", False):
            q = q + self.rng.normal(0, 0.05, 12)
        self.data.qpos[7:] = q
        self.data.qvel[:] = 0
        self.set_cmd(opts["cmd"] if "cmd" in opts else [0.0, 0.0, 0.0])
        # 票 189 刀 37：场景路径逐回合镜像旗标（dr.mirror_p；缺省 0=短路零抽取，
        # RNG 流零漂移）。抽取位在本 reset 全部状态性抽取之后=既有抽取序零改动。
        # 场景训练初始指令 [0,0,0] 自镜像=恒等（评测路径显式 cmd 时 mirror_p 恒 0）。
        self._draw_mirror_flag()
        if self._mirror:
            self._cmd = mirror_cmd(self._cmd)
        self._last_act[:] = 0
        self._reset_act_buf()  # 票 195：延迟缓冲复位（delay=0 = no-op 零变化）
        self._skill_act[:] = 0       # 票 189 刀 7：教师闭环上下文复位（零=技能静止态）
        self._skill_act_prev[:] = 0
        self._steps = 0
        self._pivot_seg = None  # 票 189 刀 10：pivot 段不跨回合
        # 票 189 刀 30：段状态跨回合清零补齐（刀 26/27 直行段字段在基类 reset 有、
        # 场景 reset 漏补=跨回合泄漏——票 194 同族；泄漏效应=上回合段活动期终止时
        # 下回合开局 _straight_until 残留使「段自身维护保持步」守卫失效→重采样事件
        # 逐步连抽至恰逢直行段置令（几何 ~2 步=0.04s churn）+ 期间耐力账本参考系
        # 为上回合段起点（≤2 步污染）。修复与本刀 _arc_until 字段同步补齐。
        self._straight_until = None  # 票 189 刀 26：直行段不跨回合（场景 reset 补齐）
        self._straight_state = None  # 票 189 刀 27：段级参考系/里程碑账本不跨回合
        self._seg_track_pay = 0.0  # 票 189 刀 32：段末质量档待付额不跨回合（场景 reset 补齐）
        self._arc_until = None  # 票 189 刀 30：弧线段不跨回合
        self._x_prev, self._y_prev = x, y
        self._yaw_prev = yaw
        self._err_acc = []
        self._foot_prev_xy = None
        mujoco.mj_forward(self.model, self.data)
        # 票 194：场景 reset 跳过基类 reset（无走廊采样），基类每回合复位段显式补齐——
        # 否则 _phase 相位钟（obs 尾段 [sin φ,cos φ]）与足端统计跨回合残留，行结局成
        # 前驱历史的函数（票 189 刀 8 根因）。语义=基类 reset line 417/428-432 逐字。
        self._phase = 0.0
        self._phase_cmd = None
        contact = self._feet_contact_flags()
        self._foot_prev_contact = contact.copy()
        self._foot_air_time = np.zeros(len(self.foot_gids))
        rel = self.data.geom_xpos[self.foot_gids][:, 2] - float(self.data.qpos[2])
        self._foot_rel_z0 = float(np.mean(rel)) if rel.size else 0.0
        if self._resample_on:
            # 基类 reset 同款：新回合从全新保持步起算（评测 cmd_resample_s=0 不进分支=零抽取）
            self._cmd_next = self._draw_cmd_hold()
        info = {"scene": self.scene_name, "mode": self.scene_mode, "robot": self.robot.key,
                "spawn": [x, y, yaw], "ground_z": gz, "waypoints": self.default_waypoints}
        return self._obs(), info

    def step(self, action):
        obs, reward, terminated, truncated, info = super().step(action)
        if truncated and not terminated:
            # 场景模式：撑满/超时不是走廊 rms 成功语义，交给跟随器/评测器判成功
            info["terminal_result"] = "truncated"
        info["ground_z"] = self.ground_z(float(info["x"]), float(info["y"]))
        return obs, reward, terminated, truncated, info

    # ---- 证据渲染（场景感知相机） ----
    def render_frame(self, width=960, height=720, follow=True, topdown=False) -> np.ndarray:
        mujoco.mj_forward(self.model, self.data)
        if not hasattr(self, "_renderer"):
            self._renderer = mujoco.Renderer(self.model, height=height, width=width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        if topdown:
            lo, hi = np.asarray(self.scene_info["bbox_min"]), np.asarray(self.scene_info["bbox_max"])
            cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
            cam.lookat[:] = [cx, cy, 0.0]
            span = max(hi[0] - lo[0], hi[1] - lo[1])
            cam.distance, cam.azimuth, cam.elevation = span * 0.75, -90, -89
        else:
            x, y = float(self.data.qpos[0]), float(self.data.qpos[1])
            cam.lookat[:] = [x, y, 0.35]
            # 距离随场景收缩：室内小场景 5m 相机会落在墙外（实测 office_0 全灰帧）
            cam.distance = float(np.clip(0.6 * self.scene_info["statistic_extent"], 1.5, 5.0))
            cam.azimuth, cam.elevation = -90, -18
        self._renderer.update_scene(self.data, camera=cam)
        return self._renderer.render().copy()

    def export_scene_json(self) -> dict:
        """场景装配摘要（评测 JSON 落盘用）。"""
        return {"scene": self.scene_name, "mode": self.scene_mode,
                "bbox_min": self.scene_info["bbox_min"], "bbox_max": self.scene_info["bbox_max"],
                "n_geoms": self.scene_info["n_geoms"], "ground_plane": self.scene_info["ground_plane"],
                "spawn": self.default_spawn, "waypoints": self.default_waypoints}

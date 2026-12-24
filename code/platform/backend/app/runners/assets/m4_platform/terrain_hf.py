# M4 平台自持训练包 · 程序化 hfield 地形课程（票 130 刀 2，legged_gym terrain.py 同款机制）
# 训练世界 = 一条 hfield 地形条带（12×3m @5cm，数据逐回合原地重生成、零重编译），难度级
# level/(levels-1) 缩放特征幅度（台阶 0.05→0.23m 渐进、坡度渐进、粗糙度渐进）——与 legged_gym
# 「难度×类型网格 + 走出半块地升级」同构：类型分布沿用 feature_probs 键（flat→缓起伏 /
# ramp→坡段 / stairs→台阶域 / rough→粗糙噪声 / mixed→坡+台+糙拼接 / narrow→抬面窄脊），
# 逐 env 维护当前难度级（episode 终局按推进量升降级，env_velocity 侧记账）。
# 为何 hfield 而非 box 槽位：128c 五连隔离实验归因 = hfield 多点接触反馈驱动纯本体 obs
# 策略极限环（plane 同策略可走）——课程必须在同种接触表示上训练才能把该分布纳入域内；
# box 条带训练出的接触分布与部署世界（kannonzaki/hautefort hfield）不同构。
# 纯 numpy（code/.venv 无 scipy）：平滑用滑动均值，噪声用 rng 白噪+低通。
import numpy as np

# ---- 条带几何（spawn 侧留 ≥2m 平地；票 130 复盘 A2） ----
# 条带 8m：episode（10-20s × 实速 ~0.35-0.5m/s）内「走出半块地」（4m）可达——升级门必须在
# episode 时长内可达成，否则课程永不升级（12m 条带实勘教训：0.5×12=6m > 10s×0.4m/s）。
# 分辨率 0.2m = kannonzaki/hautefort 部署资产同构（复盘 A2 拍板；0.05m 与部署是两种接触
# 分布：被动 ncon 9.88 vs 5.42、静置高度 +38.6mm vs +6.6mm）。
HF_RES = 0.2       # 网格步长 m（与部署场景 0.2m 同构）
HF_LEN = 13.0      # 条带 x 跨度 m（vx 上限 1.0×10s=10m + 缓冲；旧 8m 会让快走 episode 冲出条带端）
HF_X0 = -2.0       # 数据列 0 的世界 x（spawn x=0 后方留 2m）
HF_HALF_W = 6.0    # 条带半宽 m（纯 hfield 无 plane 兜底：3m 宽条带会把横向指令走出边缘
                   # 摔落——B1 训练实锤 fall 44~72%；8m 仍有边缘摔，12m 宽覆盖 vy±0.4×10s）
HF_PAD = 2.4       # 出发平地段长 m：从 x=-2 到 x=+0.4（spawn 及其后足全在平地）
HF_ZMAX = 1.0      # 高程归一化基准 m（MuJoCo elevation = data × size_z；本模块直接产米制 z）
# hfield 接触预判壳 m（复盘 B1 诊断）：hfield 碰撞在 0.2m 网格上接触切换不连续，
# 平面预训练策略直接上 hfield 会跌到 0.16m/s 甚至摔（contact ncon 2.1→4.2）；
# margin=0.008~0.012 让脚在距表面 1cm 内即生成接触、平滑切换（t124gp 复测 0.33m/s
# + 撑满 500 步；0.002/0.005/0.02/0.03 都更差）。部署场景 hfield 同口径（scene_l0）。
HF_MARGIN = 0.01

N_COLS = int(round(HF_LEN / HF_RES)) + 1          # 41
N_ROWS = int(round(2 * HF_HALF_W / HF_RES)) + 1   # 16
PAD_IX = int(round(HF_PAD / HF_RES))              # 12

# hfield geom 中心 = 世界 x 中心（MuJoCo 以 geom pos 为网格中心；A1 同款）
HF_CENTER_X = HF_X0 + HF_LEN / 2.0                # 2.0

KINDS = ("flat", "ramp", "stairs", "rough", "mixed", "narrow", "descent", "threshold",
         "stairclimb", "slope_rough")  # 与 feature_probs 键同面

# 票 132 主刀 T1：仅 hfield 课程世界支持的 kind（box 槽位无对应地形，env reset fail-fast）
# 票 158 刀 1：slope_rough 同族入列（坡×纹理叠加，hfield 课程专属）
HFIELD_ONLY_KINDS = ("descent", "threshold", "stairclimb", "slope_rough")

# 分 kind 课程（复盘 A2/Phase B2）：按难度级逐阶段放开类型，避免早期在 stairs/rough
# 上 fall-spiral（8 env + 64×64 下摔几次就把策略推回站立）。比例门随 terrain_levels 缩放。
# 票 132：descent/threshold 从 0.50 档进入（低 d 版本随 stage 暴露，幅值随 level 缩放）；
# 票 132 T2：stairclimb 同节奏进 0.50/0.75 档。既有 cfg 不配新 kind 时经 env 的
# avail∩_kinds 过滤，可用集与 RNG 流逐位不变。
# 票 158 刀 1：slope_rough（持续坡×rough 纹理叠加，钩尖失败面暴露域）按同节奏进
# 0.50/0.75 档；d=0 起步档=5.7°坡+2cm 纹理（实勘毒性带 4~15°×2~7cm std 的超集）。
KIND_STAGES = ((0.25, ("flat",)),
               (0.50, ("flat", "ramp", "descent", "threshold", "stairclimb", "slope_rough")),
               (0.75, ("flat", "ramp", "stairs", "descent", "threshold", "stairclimb",
                       "slope_rough")),
               (1.01, KINDS))

# 台阶高度渐进（legged_gym step_height = 0.05 + 0.18·difficulty，封顶 0.23m）
STEP_H0, STEP_H1 = 0.05, 0.23
# 坡度渐进（弧度）：d=0 时 ~6°，d=1 时 ~26°（kannonzaki apron 目标坡比 20° 同档）
SLOPE_A0, SLOPE_A1 = 0.10, 0.45
# 粗糙幅度渐进（m，低通白噪量级）
ROUGH_A0, ROUGH_A1 = 0.02, 0.12

# ---- 票 132 主刀 T1（预注册 .scratch/sim2real-v3/132/prereg_throat_t1.md b 节）----
# descent：爬升-肩-下坡剖面，肩顶 x=2.2m（episode 可达域：0.25~0.4m/s×10s）；肩高与
# 下坡坡度取 kannonzaki 西肩断面账本（肩 0.83→摔点 0.44 ≈15.6% 下坡），压缩到条带尺度。
DES_H0, DES_H1 = 0.15, 0.60   # 肩高渐进 m（d=1 下坡 4m → 坡度 15%）
DES_CLIMB_X = 2.2             # 肩顶世界 x m（坪界 0.4 起 1.8m 爬升，d=1 爬升坡 33%）
DES_RUN_X = 6.2               # 下坡终点世界 x m（下坡段 4.0m）
# threshold：门槛台→粗糙带→长堤爬升（穿喉段语义；参数取票 132 断面账本：
# Δz 0.2~0.3m@0.5m 门槛、带区粗糙、长堤 13~17% 爬升）。
THR_SILL0, THR_SILL1 = 0.10, 0.30   # 门槛台高渐进 m（断面账本 Δz 0.2~0.3m@0.5m）
THR_SILL_RUN = 0.6                  # 台阶爬升水平距 m（≈断面账本 @0.5m 档）
THR_ROUGH_LEN = 3.0                 # 粗糙带长 m（带区两摔点西侧粗糙区同尺度）
THR_CLIMB0, THR_CLIMB1 = 0.15, 0.60  # 长堤爬升渐进 m（d=1: 0.6m/3.6m=17%）
THR_CLIMB_RUN = 3.6                 # 爬升段水平距 m
# stairclimb：连续多级台阶爬升（票 132 T2，预注册 .scratch/sim2real-v3/132/prereg_throat_t2.md
# b 节；参数取〈机制回放〉实测剖面 idx6→M2：总升 0.65m/~2m 水平、连续 6+ 级 0.08~0.17m
# 台阶、均值 38% 局部 65%——sustained 阶梯结构 descent/threshold 均无）。
SC_TOTAL0, SC_TOTAL1 = 0.20, 0.65   # 总升高渐进 m（d=1 = 实测 0.65m）
SC_RUN = 2.0                        # 爬升段水平距 m（实测 ~2m）
SC_STEP_H0, SC_STEP_H1 = 0.08, 0.17  # 单级台阶高抽取域 m（实测 0.08~0.17m）
SC_N0, SC_N1 = 5, 8                 # 级数域（实测连续 6+ 级）

def strip_bounds() -> tuple[float, float, float, float]:
    """条带世界坐标范围 (x_lo, x_hi, y_lo, y_hi)。"""
    return (HF_X0, HF_X0 + HF_LEN, -HF_HALF_W, HF_HALF_W)


def kinds_for_level(level: int, n_levels: int = 10) -> tuple[str, ...]:
    """分 kind 课程：当前难度级可用的地形类型（复盘 A2）。"""
    frac = float(level) / max(n_levels - 1, 1)
    for edge, kinds in KIND_STAGES:
        if frac < edge:
            return kinds
    return KINDS


def _win(m: float) -> int:
    """低通窗口：米 → 奇数格（0.2m 网格下按物理波长而不是固定格数）。"""
    w = int(round(m / HF_RES))
    return max(1, w if w % 2 == 1 else w + 1)


def x_finish() -> float:
    """条带终点（世界 x 坐标；走出判定用）。"""
    return HF_X0 + HF_LEN - 0.5


def half_strip_x() -> float:
    """「半块地」推进门（legged_gym 升级准则的本栈映射）：走出条带一半即升级。"""
    return HF_X0 + HF_LEN / 2.0


def next_level(level: int, fell: bool, promote: bool, n_levels: int) -> int:
    """episode 终局升级记账（纯函数，可单测）：跌倒降 1 级 / 达标升 1 级 / 其余保持。
    promote 语义（票 130 刀 2）：r4 教训——位移门（走出半块地）太宽，难度级晋升后摔峰把
    策略均值推回站立吸引子（r2/r3/r4 三连塌陷同形，塌点≈级开始晋升的 1.1M 步）；改为
    **episode success（撑满且跟踪 rms 达标）才晋升**——把难度推进绑在已证能力上。
    legged_gym 位移准则由本门近似替代（能达标撑满必已走出可观距离）。"""
    if fell:
        return max(0, level - 1)
    if promote:
        return min(n_levels - 1, level + 1)
    return level


def world_xml() -> tuple[str, str]:
    """返回 (asset 段, worldbody 段)：一条 hfield geom。**pos=(HF_CENTER_X, 0, 0)**——hfield
    以 geom pos 为网格中心渲染（data[0,0]=pos+(−x_half,−y_half)）；条带世界 x∈[-2,6]，
    spawn x=0 后方留 2m 平地（复盘 A2；旧版条带从 x=0 起、spawn 后腿踩 plane）。"""
    x_half, y_half = HF_LEN / 2, HF_HALF_W
    asset = (f'    <hfield name="m4p_hf_curriculum" nrow="{N_ROWS}" ncol="{N_COLS}"\n'
             f'            size="{x_half:.3f} {y_half:.3f} {HF_ZMAX:.3f} 0.001"/>')
    world = (f'    <geom name="m4p_hf_curriculum" type="hfield" hfield="m4p_hf_curriculum" group="1"\n'
             f'          pos="{HF_CENTER_X:.3f} 0 0" margin="{HF_MARGIN:.3f}" '
             f'contype="1" conaffinity="1" rgba="0.55 0.52 0.47 1"/>')
    return asset, world


def _smooth(x: np.ndarray, win: int, axis: int) -> np.ndarray:
    """滑动均值低通（纯 numpy 等效 uniform_filter1d；win 奇数化，边缘复制 padding）。"""
    if win <= 1:
        return x
    win = win if win % 2 == 1 else win + 1
    half = win // 2
    pad = [(0, 0)] * x.ndim
    pad[axis] = (half, half)
    xp = np.pad(x, pad, mode="edge")
    sl = [slice(None)] * x.ndim
    out = np.zeros(x.shape, dtype=np.float64)
    for k in range(win):
        sl[axis] = slice(k, k + x.shape[axis])
        out += xp[tuple(sl)]
    return out / win


def _noise2d(rng: np.random.Generator, shape: tuple[int, int], amp: float,
             win: int) -> np.ndarray:
    """低通白噪起伏场（幅度 ~amp；win 控制波长，win 格 ≈ 特征波长/步长）。"""
    return _smooth(rng.normal(0.0, amp, shape), win, axis=1)


def _seg_profile(width: int, d: float, rng: np.random.Generator, kind: str) -> np.ndarray:
    """x 方向高程剖面（width 列，局部坐标从 0 起），行广播用。"""
    prof = np.zeros(width)
    if kind == "slope":
        n_seg = int(rng.integers(4, 7))
        seg_len = width * HF_RES / n_seg
        i = 0
        for k in range(n_seg):
            sl = float(rng.uniform(SLOPE_A0, SLOPE_A0 + (SLOPE_A1 - SLOPE_A0) * d))
            sl *= 1.0 if rng.random() < 0.5 else -1.0
            i_end = int(seg_len * (k + 1) / HF_RES)
            i_end = min(i_end, width)
            prof[i:i_end] = (prof[i - 1] if i > 0 else 0.0) \
                + np.cumsum(np.full(i_end - i, sl * HF_RES))
            i = i_end
        if i < width:  # 末段线性收回 0（条带端不悬空）
            prof[i:] = prof[i - 1] * (1.0 - np.cumsum(np.ones(width - i)) / (width - i))
        if prof.size and prof.min() < 0.0:
            # 坡度随机游走净负漂移时整场 <0 → build() 的 clip(z≥0) 会把坡全削平成平地
            # （横坡种子 6 实锤全零场；纵坡同病，~1/3 ramp 世界退化）。抬升基准到 min=0，
            # 坡度/形状逐点不变；坪边渐入由 build() 的加宽 taper 承担。
            prof -= prof.min()
    elif kind == "stairs":
        # 金字塔台阶（legged_gym 同款：先上 n 级 → 平台 → 下 n 级；随机游走上下在 L0 就
        # 把 plane 策略挡死——ctl 策略 L0 随机游走台阶实速 9~12%， monotone 上行才可学）
        rise_hi = 0.02 + (STEP_H1 - 0.02) * d
        n_up = int(rng.integers(3, 6))
        rise = float(rng.uniform(0.02, rise_hi))
        tread = float(rng.uniform(0.5, 0.9))
        x = 0.0
        for k in range(1, n_up + 1):  # 上行
            prof[int(x / HF_RES): int(min(x + tread, width * HF_RES) / HF_RES)] = rise * k
            x += tread
        plat = float(rng.uniform(0.8, 1.2))
        prof[int(x / HF_RES): int(min(x + plat, width * HF_RES) / HF_RES)] = rise * n_up
        x += plat
        for k in range(n_up, 0, -1):  # 下行
            prof[int(x / HF_RES): int(min(x + tread, width * HF_RES) / HF_RES)] = rise * k
            x += tread
        if x < width * HF_RES:
            prof[int(x / HF_RES):] = 0.0
    elif kind == "rough":
        amp = ROUGH_A0 + (ROUGH_A1 - ROUGH_A0) * d
        prof += _noise2d(rng, (1, width), amp, win=_win(0.3))[0]
        prof += _noise2d(rng, (1, width), amp * 0.5, win=_win(0.9))[0]
    else:
        raise ValueError(kind)
    return prof


def _build_flat(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """缓起伏平原：d=0 近全平（5mm——128c 失效面就是「平 hfield」，必须入域），随 d 起伏加深。"""
    z += _noise2d(rng, z.shape, 0.005 + 0.025 * d, win=_win(1.2))
    return z


def _build_slope(z: np.ndarray, d: float, rng: np.random.Generator,
                 lateral: bool = False) -> np.ndarray:
    """坡段。lateral=False（既有口径）：剖面沿 x、行广播——体朝 +x 前进时是纵坡（俯仰）。
    lateral=True（票 130 斜坡专项）：剖面沿 y、列广播——前进向沿等高线、坡度在体侧
    （横滚）。 spawn 坪由 build() 的 pad 清零 + 坪边 taper 统一处理：横坡场在坪内被
    s(x) 渐入（无 x 向悬崖），狗前行渐入侧倾地面、vy 指令即横穿坡度。"""
    if lateral:
        z += _seg_profile(z.shape[0], d, rng, "slope")[:, None]
    else:
        z += _seg_profile(z.shape[1], d, rng, "slope")[None, :]
    z += _noise2d(rng, z.shape, 0.008 + 0.02 * d, win=_win(0.45))
    return z


def _build_stairs(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    z += _seg_profile(z.shape[1], d, rng, "stairs")[None, :]
    z += _noise2d(rng, z.shape, 0.006 + 0.012 * d, win=_win(0.35))
    return z


def _build_rough(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    return _build_flat(z, d, rng) + _seg_profile(z.shape[1], d, rng, "rough")[None, :]


def _build_slope_rough(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """票 158 刀 1：持续坡×rough 纹理叠加（既有课程缺口——ramp=解析平滑坡、rough=平地
    纹理、mixed=拼接非叠加；hautefort 钩尖实勘毒性带=中坡 4~15°×足尺度纹理，四系谱
    策略全灭）。轴向 rng 内部 50/50 纵/横=俯仰与滚转都暴露（不接 terrain_lateral_p，
    该旋钮语义保持 ramp 专属）；纹理幅值随 d（2~12cm 低通），与 real map 毒性带同档。"""
    lateral = bool(rng.random() < 0.5)
    z = _build_slope(z, d, rng, lateral=lateral)
    return z + _seg_profile(z.shape[1], d, rng, "rough")[None, :]


def _build_mixed(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """拼接域：条带纵向切 3 段（坡/台阶/粗糙随机序），段间 ±3 列过渡带平滑。"""
    order = list(rng.permutation(["slope", "stairs", "rough"]))
    n = z.shape[1]
    i0 = max(PAD_IX, 1)
    i1, i2 = i0 + (n - i0) // 3, i0 + 2 * (n - i0) // 3
    for name, (a, b) in zip(order, ((i0, i1), (i1, i2), (i2, n))):
        sub = np.zeros((z.shape[0], b - a))
        if name == "slope":
            _build_slope(sub, d, rng)
        elif name == "stairs":
            _build_stairs(sub, d, rng)
        else:
            _build_rough(sub, d, rng)
        z[:, a:b] = sub
    for c in (i1, i2):
        bl = slice(max(0, c - 3), min(n, c + 3))
        z[:, bl] = _smooth(z[:, bl], 7, axis=1)
    return z


def _build_narrow(z: np.ndarray, d: float, rng: np.random.Generator) -> float:
    """抬面窄脊（narrow 的 hfield 化）：平地 + 沿 x 窄脊（高 0.12m，宽 0.65→0.35m 随 d 收窄）。
    出脊判定沿用 box 世界口径（|y| > half_w − margin），half_w 返回给 env。"""
    ys = np.linspace(-HF_HALF_W, HF_HALF_W, z.shape[0])
    w = float(np.clip((0.65 - 0.3 * d) * rng.uniform(0.9, 1.1), 0.3, 0.8))
    ridge = np.exp(-(ys / max(w / 2 / 1.6, 1e-3)) ** 4) * 0.12  # 超高斯剖面=平顶窄脊+陡肩
    z += ridge[:, None]
    z += _noise2d(rng, z.shape, 0.004, win=_win(0.75))
    return w / 2


def _build_descent(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """爬升-肩-下坡剖面（行广播全幅宽）：坪 → 线性爬升至肩高 → 线性下坡回 0 → 平尾。
    票 132 (c+)：B4 系谱（box 世界短条带）无「持续下坡×弧线转」经历=侧翻根因——本 kind
    提供地形面，指令面由 env 的 descent_turn_p 耦合注入。d=0 肩高 0.15m（下坡 ~4%），
    d=1 肩高 0.6m/下坡 15%（场景西肩 15.6% 同档）。肩顶即折返（无平台，坡肩语义）。"""
    h = DES_H0 + (DES_H1 - DES_H0) * d
    i_top = int(round((DES_CLIMB_X - HF_X0) / HF_RES))
    i_run1 = int(round((DES_RUN_X - HF_X0) / HF_RES))
    prof = np.zeros(z.shape[1])
    prof[PAD_IX:i_top] = h * np.arange(1, i_top - PAD_IX + 1) / (i_top - PAD_IX)
    prof[i_top:i_run1] = h * (1.0 - np.arange(1, i_run1 - i_top + 1) / (i_run1 - i_top))
    z += prof[None, :]
    z += _noise2d(rng, z.shape, 0.008 + 0.025 * d, win=_win(0.45))
    return z


def _build_threshold(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """门槛台→粗糙带→长堤爬升（行广播全幅宽，剖面任意前行路线必经=门槛语义）。
    票 132 断面账本参数：台高 0.1→0.3m@0.6m（Δz 0.2~0.3m@0.5m 档）、带内低通粗糙
    （0.03+0.07d，现失败线邻域 max 邻步 0.41 的亚网格粗糙同量级）、爬升至台+堤
    （d=1: 0.3+0.6=0.9m，喉部 0.66→长堤 1.47 的压缩映射）。hfield 世界无结构壁——
    喉口几何语义不入训练域（Q1：狗口径碰撞全开放，墙非狗障碍）。"""
    s = THR_SILL0 + (THR_SILL1 - THR_SILL0) * d
    c = THR_CLIMB0 + (THR_CLIMB1 - THR_CLIMB0) * d
    i_sill1 = PAD_IX + max(1, int(round(THR_SILL_RUN / HF_RES)))
    i_rough1 = i_sill1 + int(round(THR_ROUGH_LEN / HF_RES))
    i_climb1 = i_rough1 + int(round(THR_CLIMB_RUN / HF_RES))
    prof = np.zeros(z.shape[1])
    prof[PAD_IX:i_sill1] = s * np.arange(1, i_sill1 - PAD_IX + 1) / (i_sill1 - PAD_IX)
    prof[i_sill1:i_rough1] = s
    prof[i_rough1:i_climb1] = s + c * np.arange(1, i_climb1 - i_rough1 + 1) / (i_climb1 - i_rough1)
    # 条带端不悬空（ramp「末段线性收回 0」同款）：长堤远侧下坡收回 0，防条带端边缘摔
    prof[i_climb1:] = (s + c) * (1.0 - np.arange(1, z.shape[1] - i_climb1 + 1)
                                 / (z.shape[1] - i_climb1))
    z += prof[None, :]
    band = np.zeros(z.shape)
    band[:, i_sill1:i_rough1] = 1.0
    z += band * _noise2d(rng, z.shape, 0.03 + 0.07 * d, win=_win(0.3))
    z += _noise2d(rng, z.shape, 0.006, win=_win(0.75))
    return z


def _build_stairclimb(z: np.ndarray, d: float, rng: np.random.Generator) -> np.ndarray:
    """连续多级台阶爬升（行广播全幅宽）：坪 → n 级 0.08~0.17m 台阶连排升至总升高 →
    条带端线性收回 0（threshold 同款防边缘摔）。票 132〈机制回放〉实测剖面 idx6→M2
    （总升 0.65m/~2m、连续 6+ 级、均值 38% 局部 65%）——「sustained 多级阶梯」结构
    descent（平滑坡）/threshold（单台阶）均无，本 kind 补该结构。单级高自 U(SC_STEP_H0,
    SC_STEP_H1) 抽取后归一缩放到总升高（d 缩放总升，级数与相对台阶域随 d 不变）。"""
    total = SC_TOTAL0 + (SC_TOTAL1 - SC_TOTAL0) * d
    n = int(rng.integers(SC_N0, SC_N1 + 1))
    w = rng.uniform(SC_STEP_H0, SC_STEP_H1, n)
    cum = np.concatenate([[0.0], np.cumsum(total * w / w.sum())])
    i_run = int(round(SC_RUN / HF_RES))
    prof = np.zeros(z.shape[1])
    x = PAD_IX
    for k in range(n):  # 每级：块首格即升至该级累计高（踏面 = 块内余格）
        nxt = PAD_IX + int(round((k + 1) * i_run / n))
        prof[x:nxt] = cum[k + 1]
        x = nxt
    tail = z.shape[1] - x
    prof[x:] = total * (1.0 - np.arange(1, tail + 1) / tail)
    z += prof[None, :]
    z += _noise2d(rng, z.shape, 0.006 + 0.012 * d, win=_win(0.35))
    return z


def build(kind: str, d: float, rng: np.random.Generator,
          lateral_p: float = 0.0) -> tuple[np.ndarray, dict]:
    """生成一条课程地形（米制 z 场 + info）。d ∈ [0,1] 难度分数；出发坪恒 0 高程，
    坪边 0.25m 线性过渡（消除生成场在坪界的硬台阶）。返回 (z[N_ROWS,N_COLS], info)。
    确定性：同 (kind, d, rng 状态) 逐位一致——训练/评测同 seed 可复现。
    lateral_p（票 130 斜坡专项，默认 0）：kind=="ramp" 时以该概率生成 y 向横坡替 x 向
    纵坡；=0 时不消耗 RNG 抽取（短路），既有路径逐位零变化。"""
    assert kind in KINDS, f"课程地形未知类型 {kind!r}"
    d = float(np.clip(d, 0.0, 1.0))
    lateral = bool(kind == "ramp" and lateral_p > 0.0 and rng.random() < lateral_p)
    z = np.zeros((N_ROWS, N_COLS), dtype=np.float64)
    half_w = float("inf")
    if kind == "flat":
        z = _build_flat(z, d, rng)
    elif kind == "ramp":
        z = _build_slope(z, d, rng, lateral=lateral)
    elif kind == "stairs":
        z = _build_stairs(z, d, rng)
    elif kind == "rough":
        z = _build_rough(z, d, rng)
    elif kind == "mixed":
        z = _build_mixed(z, d, rng)
    elif kind == "narrow":
        half_w = _build_narrow(z, d, rng)
    elif kind == "descent":
        z = _build_descent(z, d, rng)
    elif kind == "threshold":
        z = _build_threshold(z, d, rng)
    elif kind == "stairclimb":
        z = _build_stairclimb(z, d, rng)
    elif kind == "slope_rough":
        z = _build_slope_rough(z, d, rng)
    np.clip(z, 0.0, HF_ZMAX, out=z)
    z[:, :PAD_IX] = 0.0
    # 坪边线性过渡：0.3m 基准（纵坡剖面经 min 抬升后坪边即全幅值、横坡场全幅值依赖 y），
    # ramp 场按「每列爬升 ≤ 最陡训练纵坡 SLOPE_A1×HF_RES」加宽——否则半米高差在 0.6m 内
    # 爬完 ≈40° 陡坎，超出已训纵坡档（非 ramp 路径逐位不变）。
    taper = max(1, int(round(0.3 / HF_RES)))
    if kind in ("ramp", "slope_rough") and z.shape[1] > PAD_IX:
        hmax = float(z[:, PAD_IX:].max())
        taper = max(taper, int(np.ceil(hmax / (SLOPE_A1 * HF_RES))))
    taper = min(taper, N_COLS - PAD_IX)
    if taper > 0:
        ramp = np.linspace(0.0, 1.0, taper + 2)[1:-1]
        z[:, PAD_IX:PAD_IX + taper] *= ramp[None, :]
    info = {"x_finish": x_finish(), "half_w": half_w, "difficulty": d, "lateral": lateral}
    return z, info


def to_hfield_data(z: np.ndarray) -> np.ndarray:
    """米制 z → MuJoCo hfield data（elevation = data × HF_ZMAX 口径，行0=-y/列0=-x）。"""
    return np.clip(z / HF_ZMAX, 0.0, 1.0).ravel(order="C")

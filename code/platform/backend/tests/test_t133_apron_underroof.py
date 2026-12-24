"""票 133 刀 0① · apron 渲染收窄 under-roof 列测试单测（ground_apron_visual.py）。

票 132 挂账修法：src=3 外推填充里的「重建内部洞」（隧道/廊道地板）会铺出浅色平片
伪影。两段判据：①列测试——该节点列内视觉网格**最低**顶点仍高出填充面 overhead 米
以上（顶盖下且网格不落到地面）；②局部包围——4 正交方向中 ≥min_dirs 方向在
dir_radius 内有观测格（内部洞四周被观测包围；「重建截断墙」裙边只有内侧一面有
观测，防过剔——纯①实测把堡垒山坡裙边剃成筛子，kannonzaki 10,030 格过剔留账）。
覆盖契约：
  1. 隧道形合成场景——src=3 洞节点列上方有壳体顶盖 → 剔出不铺；开口裙边（列内
     无顶点）→ 保留。
  2. 列最低顶点守卫——「墙列」（顶点从近地面连到高处）不算顶盖，贴墙 src=3 保留。
  3. 局部包围——顶盖下但仅一面有观测（截断墙裙边）→ min_dirs=3 保留、min_dirs=0
     （纯列测试）剔出。
  4. overhead=0 或无顶点输入 = 旧口径全铺（回归契约）。
  5. build_apron_mesh 端到端——under-roof 节点的 2×2 四边形消失；drop 偏置不变。

约定：网格「格」=节点（apron quad 以 2×2 节点为单位，z 存于节点）；顶点坐标取
idx*RES 精确落列。合成网格为主（无资产依赖）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def _load(name: str):
    if str(SCRIPTS) not in sys.path:
        sys.path.insert(0, str(SCRIPTS))
    spec = importlib.util.spec_from_file_location(f"t133apron_{name}", SCRIPTS / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"t133apron_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


gav = _load("ground_apron_visual")

RES = 0.2
GROUND_Z = 1.0


def _mk_scene():
    """8×8 节点合成场景：src=0 外圈定界 + src=1 观测 + 中心 2×2 src=3 洞 +
    角部 src=3 裙边节点 (6,1)（三面无观测=截断墙裙边形）。"""
    n = 8
    src = np.ones((n, n), dtype=np.uint8)
    src[0, :] = src[-1, :] = src[:, 0] = src[:, -1] = 0
    src[3:5, 3:5] = 3        # 内部洞（隧道地板候选，2×2 节点）
    src[6, 1] = 3            # 角部裙边候选（仅 +x/+y 内侧有观测）
    z = np.full((n, n), GROUND_Z)
    lo = np.array([0.0, 0.0])
    return z, src, lo


def _verts_at(nodes, ztop):
    """节点 (i,j) 列中心顶点（x=y=j*RES, i*RES；列索引按 round((x-lo)/res)）。"""
    return np.asarray([[j * RES, i * RES, ztop] for i, j in nodes], dtype=float)


def test_internal_hole_with_roof_is_skipped():
    z, src, lo = _mk_scene()
    verts = np.vstack([_verts_at([(3, 3), (3, 4), (4, 3), (4, 4)], 3.0),  # 洞上方 2m 顶盖
                       _verts_at([(6, 1)], 3.0)])                          # 角部裙边也有顶盖
    roof = gav.under_roof_cells(z, src, lo, RES, verts, overhead=1.0)
    assert roof[3, 3] and roof[3, 4] and roof[4, 3] and roof[4, 4]
    # 角部裙边：顶盖命中但只有 2 方向观测 → 局部包围保留
    assert not roof[6, 1]
    # 观测格不判、无顶点的裙边格保留
    assert not roof[2, 2] and not roof[5, 5]


def test_enclosure_refinement_separates_hole_from_cut_wall_skirt():
    z, src, lo = _mk_scene()
    verts = np.vstack([_verts_at([(3, 3)], 3.0), _verts_at([(6, 1)], 3.0)])
    pure = gav.under_roof_cells(z, src, lo, RES, verts, overhead=1.0, min_dirs=0)
    assert pure[3, 3] and pure[6, 1]           # 纯列测试两处都剔（过火口径）
    enc = gav.under_roof_cells(z, src, lo, RES, verts, overhead=1.0, min_dirs=3)
    assert enc[3, 3] and not enc[6, 1]         # 包围判据只剔内部洞


def test_wall_column_guard_keeps_wall_adjacent_fill():
    z, src, lo = _mk_scene()
    # 墙列：顶点从近地面连到高处——列最低顶点低于填充面+1 → 不算顶盖
    verts = np.vstack([_verts_at([(3, 3)], 1.1), _verts_at([(3, 3)], 3.0)])
    roof = gav.under_roof_cells(z, src, lo, RES, verts, overhead=1.0)
    assert not roof[3, 3]


def test_overhead_threshold_respected():
    z, src, lo = _mk_scene()
    verts = _verts_at([(3, 3)], 1.8)  # 高出 0.8m
    assert not gav.under_roof_cells(z, src, lo, RES, verts, overhead=1.0)[3, 3]
    assert gav.under_roof_cells(z, src, lo, RES, verts, overhead=0.5)[3, 3]


def test_zero_overhead_or_no_verts_is_legacy_fullsurf():
    z, src, lo = _mk_scene()
    verts = _verts_at([(3, 3), (3, 4), (4, 3), (4, 4)], 5.0)
    assert not gav.under_roof_cells(z, src, lo, RES, verts, overhead=0.0).any()
    assert not gav.under_roof_cells(z, src, lo, RES, np.zeros((0, 3)), overhead=1.0).any()
    v_off, f_off = gav.build_apron_mesh(z, src, lo, RES, verts=verts, overhead=0.0)
    v_no, f_no = gav.build_apron_mesh(z, src, lo, RES, verts=None)
    assert v_off.shape == v_no.shape and f_off.shape == f_no.shape


def test_build_apron_mesh_drops_roof_faces_end_to_end():
    z, src, lo = _mk_scene()
    verts = _verts_at([(3, 3), (3, 4), (4, 3), (4, 4)], 3.0)
    v_a, f_a = gav.build_apron_mesh(z, src, lo, RES, verts=verts, overhead=1.0)
    v_b, f_b = gav.build_apron_mesh(z, src, lo, RES, verts=None, overhead=1.0)
    # 剔 4 个内部节点 → 含任一被剔节点的 quad 全消（2×2 规则防 T 型裂缝）：
    # 3×3 quad 块 = 9 quad = 18 三角
    assert len(f_b) - len(f_a) == 18
    assert len(v_a) < len(v_b)
    # drop 偏置仍生效（顶点 z = 面高 - 0.02）
    assert np.isclose(v_a[:, 2].min(), GROUND_Z - 0.02)
    # 剔除节点不再出现在网格顶点里
    for i, j in [(3, 3), (3, 4), (4, 3), (4, 4)]:
        assert not np.any(np.isclose(v_a[:, 0], j * RES) & np.isclose(v_a[:, 1], i * RES))

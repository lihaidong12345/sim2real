"""票 170B · ego 相机锚框投影单测(纯几何,base 直跑)。
相机约定=网关 _cam_tick 同式(标定探针 .scratch/scripts/t170b/calib_ego_cam.py 实证):
az=-yaw-90、elev=-18、fovy=45;正东 yaw=0 视线朝东。"""
import math

from app.services.cam_anchors import cam_basis, project_defects, project_point

CAM = {"eye": [0.0, 0.0, 0.4], "yaw_deg": 0.0, "elev_deg": -18.0,
       "fovy": 45.0, "w": 480, "h": 270}
G1 = {"id": "G1", "type": "crack", "band": "ground", "pos": [3.0, 0.0, 0.0],
      "size": [1.92, 0.6], "normal": [0, 0, 1]}


def test_basis_yaw0_faces_east():
    """yaw=0(东)→ fwd=东偏下 −18°;right=南(z-up 右手系)。"""
    fwd, right, up = cam_basis(0.0, -18.0)
    assert fwd[0] > 0 and abs(fwd[1]) < 1e-9 and fwd[2] < 0
    assert abs(right[1] + 1.0) < 1e-6 and abs(right[0]) < 1e-6
    # 单位性
    assert abs(math.hypot(*fwd) - 1.0) < 1e-9


def test_project_center_and_depth():
    """正前方 3m 点 → 画面中心(u=240);低于视线(地面)→ v 略偏上。
    深度=沿视线分量(俯角 −18°):zc=3·cos18°+0.4·sin18°≈2.977,非欧氏距。"""
    pr = project_point([3.0, 0.0, 0.0], CAM["eye"], 0.0, -18.0, 45.0, 480, 270)
    assert pr is not None
    u, v, zc = pr
    assert abs(u - 240.0) < 1e-6
    assert 0.0 < v < 135.0          # 地面点在画面上半(俯视)
    assert abs(zc - (3.0 * math.cos(math.radians(18.0)) + 0.4 * math.sin(math.radians(18.0)))) < 1e-6


def test_project_behind_none():
    """体后点 → None(视锥后剔除)。"""
    assert project_point([-3.0, 0.0, 0.0], CAM["eye"], 0.0, -18.0, 45.0, 480, 270) is None


def test_project_defects_box_and_cull():
    """锚框:正前 3m 实例出框(size 投影,半宽≥8px);远距 >8m 剔除;画面外剔除。"""
    insts = [
        G1,
        {**G1, "id": "G2", "pos": [20.0, 0.0, 0.0]},                # >8m 剔除
        {**G1, "id": "G3", "pos": [2.0, 0.0, 5.0]},                 # 高空出画剔除
        {**G1, "id": "G4", "pos": [-1.0, 0.0, 0.0]},                # 体后剔除
    ]
    boxes = project_defects(insts, CAM)
    assert [b["id"] for b in boxes] == ["G1"]
    b = boxes[0]
    assert abs((b["x"] + b["w"] / 2) - 240.0) < 2.0
    assert b["w"] >= 16.0 and b["h"] >= 16.0   # 半宽/半高最小 8px
    assert abs(b["dist_m"] - 2.98) < 0.01      # 沿视线深度(俯角非欧氏)


def test_project_defects_yaw_follows():
    """yaw 翻转 180°:同一实例从体后变正前(网关位姿随帧驱动)。"""
    cam = {**CAM, "yaw_deg": 180.0}
    boxes = project_defects([{**G1, "pos": [-3.0, 0.0, 0.0]}], cam)
    assert len(boxes) == 1 and abs(boxes[0]["x"] + boxes[0]["w"] / 2 - 240.0) < 2.0

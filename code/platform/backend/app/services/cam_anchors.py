# 票 170B · ego 相机缺陷锚框投影(纯几何,无 mujoco——后端 pytest 直接单测)。
# 网关 cam 帧携 {eye, yaw_deg, elev_deg, fovy, w, h};defects_dog 实例(pos/size/
# type/band)世界系→相机系→像素框。相机约定=网关 _cam_tick 同式(标定探针
# .scratch/scripts/t170b/calib_ego_cam.py 实证):fwd=(-sin az·cos el, -cos az·cos el,
# sin el),az=-yaw-90;roll=0 → right=fwd×up_world,up=right×fwd;针孔
# u=cx+fx·X/Z、v=cy-fy·Y/Z,fx=fy=(h/2)/tan(fovy/2)。框=实例 size[0]×size[1]
# (长×宽 m)在深度 zc 处的像素投影,带最小高(贴地实例远距压扁)。
import math


def cam_basis(yaw_deg: float, elev_deg: float) -> tuple[list[float], list[float], list[float]]:
    """ego 相机基(fwd/right/up,世界系 ENU z-up;与网关 free camera 同式)。"""
    az = -math.radians(yaw_deg) - math.pi / 2
    el = math.radians(elev_deg)
    fwd = (-math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el))
    right = (fwd[1] * 1.0 - fwd[2] * 0.0, fwd[2] * 0.0 - fwd[0] * 1.0, 0.0)
    rl = math.hypot(*right)
    right = (right[0] / rl, right[1] / rl, 0.0)
    up = (right[1] * fwd[2] - right[2] * fwd[1],
          right[2] * fwd[0] - right[0] * fwd[2],
          right[0] * fwd[1] - right[1] * fwd[0])
    return list(fwd), list(right), list(up)


def project_point(pt: list[float], eye: list[float], yaw_deg: float, elev_deg: float,
                  fovy: float, w: int, h: int) -> tuple[float, float, float] | None:
    """单点投影 → (u, v, 深度 zc);视锥后(zz<=0)返回 None。"""
    fwd, right, up = cam_basis(yaw_deg, elev_deg)
    rx, ry, rz = pt[0] - eye[0], pt[1] - eye[1], (pt[2] if len(pt) > 2 else 0.0) - eye[2]
    zc = rx * fwd[0] + ry * fwd[1] + rz * fwd[2]
    if zc <= 1e-6:
        return None
    xc = rx * right[0] + ry * right[1] + rz * right[2]
    yc = rx * up[0] + ry * up[1] + rz * up[2]
    f = (h / 2) / math.tan(math.radians(fovy) / 2)
    return (w / 2 + f * xc / zc, h / 2 - f * yc / zc, zc)


def project_defects(instances: list[dict], cam: dict,
                    max_dist_m: float = 8.0) -> list[dict]:
    """defects_dog 实例 → 像素锚框列。cam=网关 cam 帧(eye/yaw_deg/elev_deg/fovy/w/h)。
    视锥外/深度>max_dist_m(默认 8m,雷达量程内语义)剔除;框=长×宽像素投影,
    高不足 8px 拉到 8px(贴地实例远距压扁仍可点选)。返回
    [{id,type,band,x,y,w,h,dist_m}](像素中心制,x/y=左上角)。"""
    eye = [float(v) for v in cam["eye"]]
    yaw = float(cam["yaw_deg"])
    elev = float(cam.get("elev_deg", -18.0))
    fovy = float(cam.get("fovy", 45.0))
    w, h = int(cam["w"]), int(cam["h"])
    out = []
    for inst in instances or []:
        pos = inst.get("pos")
        if not pos:
            continue
        pr = project_point(pos, eye, yaw, elev, fovy, w, h)
        if pr is None:
            continue
        u, v, zc = pr
        if zc > max_dist_m:
            continue
        size = inst.get("size") or [0.5, 0.5]
        f = (h / 2) / math.tan(math.radians(fovy) / 2)
        half_w = max(float(size[0]) / 2 / zc * f, 8.0)
        half_h = max(float(size[1]) / 2 / zc * f, 8.0)
        if u + half_w < 0 or u - half_w > w or v + half_h < 0 or v - half_h > h:
            continue  # 画面外
        out.append({"id": inst.get("id"), "type": inst.get("type"),
                    "band": inst.get("band"),
                    "x": round(max(0.0, u - half_w), 1),
                    "y": round(max(0.0, v - half_h), 1),
                    "w": round(min(2 * half_w, 2 * w), 1),
                    "h": round(min(2 * half_h, 2 * h), 1),
                    "dist_m": round(zc, 2)})
    out.sort(key=lambda b: b["dist_m"])
    return out
